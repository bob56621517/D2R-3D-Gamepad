// Console command:  3dcam
// Hotkey:           F12 (Shift+F12 also works and leaves renderdistance alone)
// While on: mouse wheel = zoom, middle mouse drag = orbit (yaw/pitch).

#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <intrin.h>
#include <xinput.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include <D2RLPlugin/context.h>
#include <D2RLPlugin/lifecycle.h>
#include <MinHook.h>

#pragma intrinsic(_ReturnAddress)

using namespace D2RL;

namespace {

// Defaults
constexpr float kFov = 60.0f;            // perspective vertical FOV (deg)
constexpr float kDist = 45.0f;           // default camera-to-pivot distance (world units); the wheel changes it
constexpr float kPitch = 22.0f;          // default pitch (deg)
// Pad-only view range. The stick position picks a point inside this range; the
// mouse keeps the original -85..60 limits and is not involved in this mapping.
constexpr float kPadPMin = -27.0f, kPadPMax = 32.0f;   // viewable pad pitch range
// Pad distance follows a straight line through the two measured stops.
constexpr float kPadDistMin = 3.5f;
constexpr float kPadPA = -27.0f, kPadDA = 3.5f;
constexpr float kPadPB =  22.0f, kPadDB = 45.0f;
constexpr float kPadT0 = (kPitch - kPadPMin) / (kPadPMax - kPadPMin);   // knob position of the default view
constexpr float kPadRate = 1.0f;   // knob units per second; releasing keeps the current view
// Pitch range the view may rest at after the stick is released (viewable goes wider).
constexpr float kPadHoldPMin = -23.0f, kPadHoldPMax = 17.0f;
constexpr float kPadHoldTMin = (kPadHoldPMin - kPadPMin) / (kPadPMax - kPadPMin);
constexpr float kPadHoldTMax = (kPadHoldPMax - kPadPMin) / (kPadPMax - kPadPMin);
constexpr float kHeight = 6.0f;          // pivot lift above the ground look-at point (world up)
constexpr float kShadowSlope = 0.5f;     // min downward slope of shadow-fit rays
constexpr bool  kWheelSwallow = true;    // don't pass the wheel to the game while on

const PluginContext* g_ctx = nullptr;
uintptr_t g_base = 0;
HMODULE g_self = nullptr;

// Gamepad: Xbox layout through XInput. The game reads the pad via XINPUT9_1_0.dll;
// we rotate the left stick by the camera yaw so "push up" stays "up on screen".
using XInputGetStateFn = DWORD (WINAPI*)(DWORD, XINPUT_STATE*);
XInputGetStateFn g_origXInput = nullptr;
DWORD g_lastPadTick = 0;
std::atomic<float> g_padT{kPadT0};
bool g_padArmed = false;   // true after the stick moved the knob and until it settles
bool g_uiMode = false;     // menu open (ESC/Menu toggles, B closes); pause stick remapping while open
bool g_menuWas = false;
bool g_bWas = false;
bool g_escWas = false;
bool g_mouseWas = false;
std::atomic<float> g_camPitch0{0.0f};   // stock camera pitch read from the live view matrix
const char* g_padDiag = "not attempted";

constexpr uint64_t RVA_CAMCOPY = 0x7BBDA0, RVA_COPY_CALL = 0x7BDA2E;   // camera operator=
constexpr uint64_t RVA_GETPROJ = 0xED67A0, RVA_VIEWREBUILD = 0xED70A0, RVA_RAYBUILD = 0xED62B0,
                   RVA_SHADOWFIT = 0xF4E4F0, RVA_SHADOWFIT_END = 0xF4FC7C;
const uint8_t kSigCamCopy[16]     = {0x48,0x83,0xEC,0x28,0x48,0x8B,0x05,0x1D,0xF5,0x20,0x02,0x48,0x33,0xC4,0x48,0x89};
const uint8_t kSigCopyCall[5]     = {0xE8,0x6D,0xE3,0xFF,0xFF};
const uint8_t kSigGetProj[16]     = {0x48,0x8B,0xC4,0x53,0x48,0x81,0xEC,0x80,0x00,0x00,0x00,0x80,0xB9,0x70,0x01,0x00};
const uint8_t kSigViewRebuild[16] = {0x48,0x89,0x5C,0x24,0x10,0x48,0x89,0x74,0x24,0x18,0x57,0x48,0x81,0xEC,0xB0,0x00};
const uint8_t kSigRayBuild[16]    = {0x48,0x8B,0xC4,0x48,0x89,0x58,0x08,0x48,0x89,0x70,0x10,0x55,0x57,0x41,0x56,0x48};

// State
std::atomic<bool> g_enabled{false};
std::atomic<float> g_dist{kDist}, g_pitch{kPitch}, g_yaw{0.0f};
std::atomic<uint32_t> g_gen{1};
std::atomic<uintptr_t> g_master{0};

// Automap rotation. The game draws the automap through the D2Prism UI command
// list: sprite commands are queued while widget draw runs, then processed later
// in the frame. Sprite commands all end up in the vertex builder 0xF8CE10,
// which turns the command rect into 4 screen-space vertices (x, y, w, u, v)
// and submits them. We hook it and, for sprites queued by the automap draw
// functions, rotate the 4 vertices around the map center by the camera yaw.
constexpr uint64_t RVA_ARMAP_TILES = 0xD6F10, RVA_ARMAP_MARKER = 0xD6DB0,
                   RVA_SPRITE_QUAD = 0xF8CE10, RVA_APPEND_CMD = 0x64C440,
                   RVA_BUILD_VERTS = 0x107D860, RVA_SUBMIT_VERTS = 0xF11AE0;
const uint8_t kSigArmapTiles[16]  = {0x48,0x89,0x5C,0x24,0x10,0x55,0x56,0x57,0x41,0x54,0x41,0x55,0x41,0x56,0x41,0x57};
const uint8_t kSigArmapMarker[16] = {0x83,0xFA,0xFF,0x0F,0x84,0x4B,0x01,0x00,0x00,0x55,0x48,0x8D,0x6C,0x24,0xF0,0x48};
const uint8_t kSigSpriteQuad[16]  = {0x48,0x89,0x5C,0x24,0x10,0x48,0x89,0x7C,0x24,0x20,0x55,0x48,0x8D,0x6C,0x24,0xB1};
const uint8_t kSigAppendCmd[16]   = {0x4C,0x8B,0xDC,0x49,0x89,0x5B,0x18,0x49,0x89,0x6B,0x20,0x56,0x57,0x41,0x56,0x48};

using ArmapTilesFn  = void (*)(int tilesetId, void* sorted, void* state, void* colors);
using ArmapMarkerFn = void (*)(uint64_t pos, int type, float scale);
using SpriteQuadFn  = void (*)(void* state, const uint8_t* cmd, void* frame, int w, int h);
using AppendCmdFn   = void* (*)(void* list, void* end, const uint8_t* begin, const uint8_t* endCmd);
using BuildVertsFn  = void (*)(void* ctx70, void* out, const void* verts, int bytes, uint32_t a5, uint32_t a6);
using SubmitVertsFn = void (*)(void* renderer, void* zero, void* pipe, void* data, uint32_t a5, uint32_t a6);

ArmapTilesFn  OrigArmapTiles;
ArmapMarkerFn OrigArmapMarker;
SpriteQuadFn  OrigSpriteQuad;
AppendCmdFn   OrigAppendCmd;
BuildVertsFn  g_buildVerts;
SubmitVertsFn g_submitVerts;

std::atomic<int> g_armCenterX{0}, g_armCenterY{0};
std::atomic<bool> g_armCenterOk{false};
SRWLOCK g_armSpriteLock = SRWLOCK_INIT;
constexpr int kMaxArmSprites = 4096;
uintptr_t g_armTileSprites[kMaxArmSprites];
int g_armTileSpriteCount = 0;
uintptr_t g_armIconSprites[kMaxArmSprites];
int g_armIconSpriteCount = 0;
thread_local int t_armapMark = 0;   // 0 = none, 1 = automap terrain tile, 2 = automap icon/marker

void RememberAutoMapSprite(uintptr_t sp, bool icon) {
    if (!sp) return;
    AcquireSRWLockExclusive(&g_armSpriteLock);
    uintptr_t* arr = icon ? g_armIconSprites : g_armTileSprites;
    int& count = icon ? g_armIconSpriteCount : g_armTileSpriteCount;
    bool exists = false;
    for (int i = 0; i < count; ++i) if (arr[i] == sp) { exists = true; break; }
    if (!exists && count < kMaxArmSprites) arr[count++] = sp;
    ReleaseSRWLockExclusive(&g_armSpriteLock);
}

bool IsAutoMapSprite(uintptr_t sp, bool icon) {
    bool found = false;
    AcquireSRWLockShared(&g_armSpriteLock);
    const uintptr_t* arr = icon ? g_armIconSprites : g_armTileSprites;
    const int count = icon ? g_armIconSpriteCount : g_armTileSpriteCount;
    for (int i = 0; i < count; ++i) if (arr[i] == sp) { found = true; break; }
    ReleaseSRWLockShared(&g_armSpriteLock);
    return found;
}

void HookArmapTiles(int tilesetId, void* sorted, uint8_t* state, void* colors) {
    if (state) {
        g_armCenterX.store(*(const int*)(state + 0x28));
        g_armCenterY.store(*(const int*)(state + 0x2C));
        g_armCenterOk.store(true);
    }
    const int prev = t_armapMark;
    t_armapMark = 1;
    OrigArmapTiles(tilesetId, sorted, state, colors);
    t_armapMark = prev;
}

void HookArmapMarker(uint64_t pos, int type, float scale) {
    const int prev = t_armapMark;
    t_armapMark = 2;
    OrigArmapMarker(pos, type, scale);
    t_armapMark = prev;
}

void* HookAppendCmd(void* list, void* end, const uint8_t* begin, const uint8_t* endCmd) {
    if (t_armapMark && begin && endCmd && endCmd - begin >= 0x50) {
        const uintptr_t sp = *(const uintptr_t*)(begin + 0x48);
        RememberAutoMapSprite(sp, t_armapMark == 2);
    }
    return OrigAppendCmd(list, end, begin, endCmd);
}

struct UiVtx { float x, y, w, u, v; };

void DrawRotatedQuad(void* state, const uint8_t* cmd, void* frame, int w, int h, float yawDeg, bool deform) {
    const float halfW = (float)w * 0.5f, halfH = (float)h * 0.5f;
    const float x0 = halfW - *(const float*)(cmd + 0x0C);
    const float x1 = halfW - *(const float*)(cmd + 0x04);
    const float y0 = halfH + *(const float*)(cmd + 0x08);
    const float y1 = halfH + *(const float*)(cmd + 0x10);
    const float u0 = *(const float*)(cmd + 0x1C), u1 = *(const float*)(cmd + 0x14);
    const float v0 = *(const float*)(cmd + 0x18), v1 = *(const float*)(cmd + 0x20);
    const float px = halfW - (float)g_armCenterX.load();
    const float py = halfH + (float)g_armCenterY.load();
    // The automap is a fixed 2:1 dimetric (isometric-like) projection of the
    // ground plane: map (X,Y) -> screen (u = X - Y, v = 0.5 * (X + Y)). To turn
    // the map in the ground plane by the camera yaw and keep that projection,
    // the screen-space transform is A * R(-yaw) * A^-1, not a plain rotation:
    //   [ cos(yaw)     2*sin(yaw) ]
    //   [ -0.5*sin(yaw) cos(yaw)  ]
    // dx/dy here are UI-space offsets (x right, y down), so dx = -(vx - px).
    const float a = yawDeg * 3.14159265f / 180.0f;
    const float cs = cosf(a), sn = sinf(a);
    float cx[4] = {x0, x1, x0, x1};
    float cy[4] = {y0, y0, y1, y1};
    if (deform) {
        for (int i = 0; i < 4; ++i) {
            const float dx = -(cx[i] - px), dy = cy[i] - py;
            const float rdx = cs * dx + 2.0f * sn * dy;
            const float rdy = -0.5f * sn * dx + cs * dy;
            cx[i] = px - rdx;
            cy[i] = py + rdy;
        }
    } else {
        // Map UI icons and unit markers: move with the rotated map centre, but
        // keep the sprite upright and undistorted.
        const float mx = (x0 + x1) * 0.5f, my = (y0 + y1) * 0.5f;
        const float dx = -(mx - px), dy = my - py;
        const float rdx = cs * dx + 2.0f * sn * dy;
        const float rdy = -0.5f * sn * dx + cs * dy;
        const float ox = (px - rdx) - mx, oy = (py + rdy) - my;
        for (int i = 0; i < 4; ++i) { cx[i] += ox; cy[i] += oy; }
    }
    const UiVtx v[4] = {
        {cx[0], cy[0], 1.0f, u0, v0},
        {cx[1], cy[1], 1.0f, u1, v0},
        {cx[2], cy[2], 1.0f, u0, v1},
        {cx[3], cy[3], 1.0f, u1, v1},
    };
    uint8_t out[0x20] = {};
    g_buildVerts((uint8_t*)state + 0x70, out, v, 0x50, 0x100, 0);
    const uint32_t a5 = *(const uint32_t*)(out + 0x10);
    const uint32_t a6 = *(const uint32_t*)(out + 0x14);
    void* renderer = *(void**)frame;
    void* pipe = *(void**)((uint8_t*)state + 0xC0);
    g_submitVerts(renderer, nullptr, pipe, *(void**)out, a5, a6);
}

void HookSpriteQuad(void* state, const uint8_t* cmd, void* frame, int w, int h) {
    if (g_enabled.load() && cmd && state && frame && g_armCenterOk.load()) {
        const float yaw = g_yaw.load();
        if (fabsf(yaw) > 0.01f) {
            const uintptr_t sp = *(const uintptr_t*)(cmd + 0x48);
            if (sp && IsAutoMapSprite(sp, false)) {
                DrawRotatedQuad(state, cmd, frame, w, h, yaw, true);
                return;
            }
            if (sp && IsAutoMapSprite(sp, true)) {
                DrawRotatedQuad(state, cmd, frame, w, h, yaw, false);
                return;
            }
        }
    }
    OrigSpriteQuad(state, cmd, frame, w, h);
}

constexpr size_t C_VIEW = 0x10, C_INVVIEW = 0x50, C_PROJ = 0x90, C_LOOKAT = 0x11C, C_LOOKAT_OK = 0x128,
                 C_EXTW = 0x148, C_EXTH = 0x14C, C_VPW = 0x150, C_VPH = 0x154, C_NEAR = 0x158,
                 C_TYPE = 0x168, C_PDIRTY = 0x170, C_VDIRTY = 0x171;

template <class T> inline T& F(uintptr_t a, size_t off) { return *(T*)(a + off); }

void Say(const char* msg) {
    if (!g_ctx) return;
    g_ctx->WriteConsoleMessage(msg, ConsoleMessageKind::Output);
    g_ctx->LogInfo(msg);
}

// Matrix math helpers (row-major)
void Mul4(const float* A, const float* B, float* C) {
    for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c)
        C[r*4+c] = A[r*4]*B[c] + A[r*4+1]*B[4+c] + A[r*4+2]*B[8+c] + A[r*4+3]*B[12+c];
}
void Vec4Mat(const float* v, const float* M, float* o) {
    for (int j = 0; j < 4; ++j) o[j] = v[0]*M[j] + v[1]*M[4+j] + v[2]*M[8+j] + v[3]*M[12+j];
}
bool Invert4(const float* m, float* out) {
    double a[4][8];
    for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j) { a[i][j] = m[i*4+j]; a[i][j+4] = i == j; }
    for (int col = 0; col < 4; ++col) {
        int piv = col;
        for (int r = col + 1; r < 4; ++r) if (fabs(a[r][col]) > fabs(a[piv][col])) piv = r;
        if (fabs(a[piv][col]) < 1e-12) return false;
        for (int j = 0; j < 8; ++j) std::swap(a[col][j], a[piv][j]);
        const double d = a[col][col];
        for (int j = 0; j < 8; ++j) a[col][j] /= d;
        for (int r = 0; r < 4; ++r) if (r != col) { const double f = a[r][col]; for (int j = 0; j < 8; ++j) a[r][j] -= f * a[col][j]; }
    }
    for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j) out[i*4+j] = (float)a[i][j+4];
    return true;
}
void AxisRot4(float* M, float ux, float uy, float uz, float t) {   // rotation about unit axis u
    const float c = cosf(t), s = sinf(t), k = 1.0f - c;
    const float R[16] = {c + ux*ux*k, uy*ux*k + uz*s, uz*ux*k - uy*s, 0,
                         ux*uy*k - uz*s, c + uy*uy*k, uz*uy*k + ux*s, 0,
                         ux*uz*k + uy*s, uy*uz*k - ux*s, c + uz*uz*k, 0,
                         0, 0, 0, 1};
    memcpy(M, R, sizeof R);
}

struct Cam { uintptr_t ptr; float proj0[16]; float extW, extH, nearZ; int type; bool haveBase, written; uint32_t lastGen; float lookSign; };
SRWLOCK g_camLock = SRWLOCK_INIT;
Cam g_cams[8];
int g_camCount = 0;

Cam* FindCam(uintptr_t c) { for (int i = 0; i < g_camCount; ++i) if (g_cams[i].ptr == c) return &g_cams[i]; return nullptr; }

// Camera-to-pivot distance.
float Radius(const Cam&) { return g_dist.load(); }

// Infinite reverse-Z perspective, same form as the game's own perspective builder
// (proj[10] = 0, proj[11] = -1, proj[14] = near), keeping the ortho view's screen offset.
void BuildProj(const Cam& c, float* M) {
    const float aspect = c.extH > 0 && c.extW / c.extH > 0.1f && c.extW / c.extH < 10.0f ? c.extW / c.extH : 16.0f / 9.0f;
    const float f = 1.0f / tanf(kFov * 3.14159265f / 360.0f);
    const float radius = Radius(c);
    const float nearZ = c.nearZ > 0.0f && c.nearZ < radius * 0.5f ? c.nearZ : radius * 0.05f;
    memset(M, 0, 64);
    M[0] = f / aspect; M[5] = f;
    M[8] = -c.proj0[12]; M[9] = -c.proj0[13];
    M[11] = -1.0f; M[14] = nearZ;
}

// Hooks
using GetProjFn = uintptr_t (*)(uintptr_t);
using ViewRebuildFn = void (*)(uintptr_t);
using RayBuildFn = void (*)(uintptr_t, float*, float*, float*);
GetProjFn OrigGetProj; ViewRebuildFn OrigViewRebuild; RayBuildFn OrigRayBuild;

using CamCopyFn = uintptr_t (*)(uintptr_t dst, uintptr_t src);
CamCopyFn OrigCamCopy;
std::atomic<bool> g_masterLogged{false};

uintptr_t HookCamCopy(uintptr_t dst, uintptr_t src) {
    const uintptr_t r = OrigCamCopy(dst, src);
    if ((uintptr_t)_ReturnAddress() == g_base + RVA_COPY_CALL + 5) g_master.store(src);
    return r;
}

uintptr_t HookGetProj(uintptr_t cam) {
    if (!cam) return OrigGetProj(cam);
    const bool wasDirty = F<uint8_t>(cam, C_PDIRTY) != 0;
    const uintptr_t ret = OrigGetProj(cam);
    AcquireSRWLockExclusive(&g_camLock);
    Cam* c = FindCam(cam);
    if (!c && g_camCount < 8) { c = &g_cams[g_camCount++]; memset(c, 0, sizeof *c); c->ptr = cam; c->lookSign = -1.0f; }
    if (c) {
        if (wasDirty || !c->haveBase) {
            memcpy(c->proj0, (void*)(cam + C_PROJ), 64); c->haveBase = true;
            c->type = F<int32_t>(cam, C_TYPE); c->extW = F<float>(cam, C_EXTW); c->extH = F<float>(cam, C_EXTH); c->nearZ = F<float>(cam, C_NEAR);
        }
        const uint32_t gen = g_gen.load();
        if (c->lastGen != gen) { F<uint8_t>(cam, C_VDIRTY) = 1; c->lastGen = gen; }
        if (g_enabled.load() && c->ptr == g_master.load()) {
            float M[16]; BuildProj(*c, M);
            memcpy((void*)(cam + C_PROJ), M, 64);
            c->written = true;
        } else if (c->written) {
            F<uint8_t>(cam, C_PDIRTY) = 1; c->written = false;
        }
    }
    ReleaseSRWLockExclusive(&g_camLock);
    return ret;
}

void HookViewRebuild(uintptr_t cam) {
    OrigViewRebuild(cam);
    if (cam) {   // diagnostic: stock camera pitch from the view the game just built
        const float* v = (const float*)(cam + C_VIEW);
        const float fl = sqrtf(v[8] * v[8] + v[9] * v[9] + v[10] * v[10]);
        if (fl > 1e-6f) g_camPitch0.store(asinf(std::clamp(-v[9] / fl, -1.0f, 1.0f)) * 57.2957795f);
    }
    if (!cam || !g_enabled.load()) return;
    AcquireSRWLockExclusive(&g_camLock);
    Cam* c = FindCam(cam);
    if (c && c->haveBase && c->ptr == g_master.load()) {
        float view[16]; memcpy(view, (void*)(cam + C_VIEW), 64);
        float P[4] = {0, 0, -Radius(*c), 1};
        if (F<uint8_t>(cam, C_LOOKAT_OK)) {   // pivot = look-at point lifted to body height (world y-up)
            const float L[4] = {F<float>(cam, C_LOOKAT), F<float>(cam, C_LOOKAT + 4) + kHeight, F<float>(cam, C_LOOKAT + 8), 1};
            Vec4Mat(L, view, P);
        }
        const float sgn = P[2] <= 0.0f ? -1.0f : 1.0f;
        const float d2r = 3.14159265f / 180.0f;
        float R[16], Ry[16], RR[16];
        AxisRot4(R, 1, 0, 0, g_pitch.load() * d2r);
        const float un = sqrtf(view[4]*view[4] + view[5]*view[5] + view[6]*view[6]);   // world up in view space
        if (g_yaw.load() != 0.0f && un > 1e-6f) { AxisRot4(Ry, view[4]/un, view[5]/un, view[6]/un, g_yaw.load() * d2r); Mul4(Ry, R, RR); memcpy(R, RR, 64); }
        float A[16]; memcpy(A, R, 64);
        A[12] = -(P[0]*R[0] + P[1]*R[4] + P[2]*R[8]);
        A[13] = -(P[0]*R[1] + P[1]*R[5] + P[2]*R[9]);
        A[14] = sgn * Radius(*c) - (P[0]*R[2] + P[1]*R[6] + P[2]*R[10]);
        float folded[16], inv[16];
        Mul4(view, A, folded);
        memcpy((void*)(cam + C_VIEW), folded, 64);
        if (Invert4(folded, inv)) memcpy((void*)(cam + C_INVVIEW), inv, 64);
        c->lookSign = sgn;
    }
    ReleaseSRWLockExclusive(&g_camLock);
}

// Mouse ray through the camera's live (our) matrices: origin at the eye, unit direction.
bool UnprojectRay(uintptr_t cam, const float* mouse, float lookSign, float* origin, float* dir) {
    float V[16], P[16], invV[16], invP[16];
    memcpy(V, (void*)(cam + C_VIEW), 64); memcpy(P, (void*)(cam + C_PROJ), 64);
    const float W = F<float>(cam, C_VPW), H = F<float>(cam, C_VPH);
    if (!(W > 0 && H > 0) || !Invert4(V, invV) || !Invert4(P, invP)) return false;
    const float nx = 2.0f * mouse[0] / W - 1.0f, ny = 1.0f - 2.0f * mouse[1] / H;
    float a[4], b[4];
    const float ca[4] = {nx, ny, 1.0f, 1}, cb[4] = {nx, ny, 0.25f, 1};   // two depths on the ray
    Vec4Mat(ca, invP, a); Vec4Mat(cb, invP, b);
    if (fabsf(a[3]) < 1e-12f || fabsf(b[3]) < 1e-12f) return false;
    float d[4] = {b[0]/b[3] - a[0]/a[3], b[1]/b[3] - a[1]/a[3], b[2]/b[3] - a[2]/a[3], 0};
    if (d[2] * lookSign < 0) { d[0] = -d[0]; d[1] = -d[1]; d[2] = -d[2]; }
    const float eye[4] = {0, 0, 0, 1};
    float ow[4], dw[4]; Vec4Mat(eye, invV, ow); Vec4Mat(d, invV, dw);
    const float n = sqrtf(dw[0]*dw[0] + dw[1]*dw[1] + dw[2]*dw[2]);
    if (!(n > 1e-9f) || fabsf(ow[3]) < 1e-12f) return false;
    for (int i = 0; i < 3; ++i) { origin[i] = ow[i] / ow[3]; dir[i] = dw[i] / n; }
    return true;
}

void HookRayBuild(uintptr_t cam, float* mouse, float* origin, float* dir) {
    const uintptr_t ra = (uintptr_t)_ReturnAddress();
    OrigRayBuild(cam, mouse, origin, dir);
    if (!cam || !mouse || !origin || !dir || !g_enabled.load()) return;
    bool world = false; float lookSign = -1.0f;
    AcquireSRWLockShared(&g_camLock);
    if (const Cam* c = FindCam(cam)) { world = c->ptr == g_master.load(); lookSign = c->lookSign; }
    ReleaseSRWLockShared(&g_camLock);
    float o[3], d[3];
    if (world && UnprojectRay(cam, mouse, lookSign, o, d)) { memcpy(origin, o, 12); memcpy(dir, d, 12); }
    // The directional shadow fits its box by intersecting screen-corner rays with the ground;
    // at shallow pitch those rays run nearly flat and the box explodes. Clamp their slope.
    if (ra >= g_base + RVA_SHADOWFIT && ra < g_base + RVA_SHADOWFIT_END && dir[1] > -kShadowSlope) {
        float hx = dir[0], hz = dir[2], hl = sqrtf(hx*hx + hz*hz);
        if (hl < 1e-6f) { hx = 0; hz = 1; hl = 1; }
        const float k = sqrtf(1.0f - kShadowSlope * kShadowSlope);
        dir[0] = hx / hl * k; dir[1] = -kShadowSlope; dir[2] = hz / hl * k;
    }
}

// Mouse
HHOOK g_mouseHook = nullptr;
DWORD g_mouseThreadId = 0;
bool g_mmbDown = false;
POINT g_mmbLast{};

bool GameFocused() {
    DWORD pid = 0; GetWindowThreadProcessId(GetForegroundWindow(), &pid);
    return pid == GetCurrentProcessId();
}

// Wheel = zoom (camera distance)
// Middle mouse drag = yaw/pitch around the player.
LRESULT CALLBACK MouseProc(int code, WPARAM w, LPARAM l) {
    if (code == HC_ACTION && g_enabled.load() && GameFocused()) {
        const auto* ms = (const MSLLHOOKSTRUCT*)l;
        if (w == WM_MOUSEWHEEL) {
            const int steps = (short)HIWORD(ms->mouseData) / WHEEL_DELTA;
            g_dist.store(std::clamp(g_dist.load() / powf(1.12f, (float)steps), 3.5f, 1500.0f));
            g_gen.fetch_add(1);
            if (kWheelSwallow) return 1;
        } else if (w == WM_MBUTTONDOWN) { g_mmbDown = true; g_mmbLast = ms->pt; }
        else if (w == WM_MBUTTONUP) g_mmbDown = false;
        else if (w == WM_MOUSEMOVE && g_mmbDown) {
            const int dx = ms->pt.x - g_mmbLast.x, dy = ms->pt.y - g_mmbLast.y;
            g_mmbLast = ms->pt;
            float yaw = g_yaw.load() + dx * 0.25f;
            yaw -= 360.0f * floorf((yaw + 180.0f) / 360.0f);
            g_yaw.store(yaw);
            g_pitch.store(std::clamp(g_pitch.load() + dy * 0.15f, -85.0f, 60.0f));
            g_gen.fetch_add(1);
        }
    } else if (code == HC_ACTION && w == WM_MBUTTONUP) g_mmbDown = false;
    return CallNextHookEx(g_mouseHook, code, w, l);
}

bool g_hooksOk = false;

void ResetView() {
    g_yaw.store(0.0f);
    g_pitch.store(kPitch);
    g_dist.store(kDist);
    g_padT.store(kPadT0);
    g_padArmed = false;
}

const char* Toggle() {
    if (!g_hooksOk) return "3dcam: unavailable - the camera hooks did not install (see log)";
    const bool on = !g_enabled.load();
    g_enabled.store(on);
    g_gen.fetch_add(1);
    if (on && !g_master.load()) return "3dcam ON - waiting for the world camera (enter a game)";
    return on ? "3dcam ON (mouse wheel = zoom, middle mouse drag = orbit)" : "3dcam OFF";
}

ConsoleCommandResult __cdecl Cmd3dcam(D2R::Game::Client*, const ConsoleCommandContext*, void*) noexcept {
    Say(Toggle());
    return ConsoleCommandResult::Handled;
}

// Gamepad
DWORD WINAPI HookXInputGetState(DWORD idx, XINPUT_STATE* st) {
    if (!g_origXInput) return ERROR_DEVICE_NOT_CONNECTED;
    const DWORD r = g_origXInput(idx, st);
    if (r != ERROR_SUCCESS || !st || idx != 0 || !g_enabled.load()) return r;
    if (g_uiMode) return r;   // menu navigation: leave the sticks untouched
    // The game uses the right stick's Y for its own zoom; it fights the 3D camera.
    st->Gamepad.sThumbRY = 0;
    const float yaw = g_yaw.load() * 3.14159265358979f / 180.0f;
    if (fabsf(yaw) < 1e-4f) return r;
    const float sx = (float)st->Gamepad.sThumbLX, sy = (float)st->Gamepad.sThumbLY;
    const float len = sqrtf(sx * sx + sy * sy);
    if (len < 2000.0f) return r;   // inside the stick deadzone
    // Screen-space rotation only. The game's own stick-to-world mapping does not
    // depend on our camera pitch, so no sin(pitch) correction is needed.
    const float c = cosf(yaw), s = sinf(yaw);
    st->Gamepad.sThumbLX = (SHORT)std::clamp(c * sx + s * sy, -32768.0f, 32767.0f);
    st->Gamepad.sThumbLY = (SHORT)std::clamp(-s * sx + c * sy, -32768.0f, 32767.0f);
    return r;
}

void InstallGamepadHook() {
    HMODULE xi = GetModuleHandleW(L"XINPUT9_1_0.dll");
    if (!xi) xi = LoadLibraryW(L"XINPUT9_1_0.dll");
    if (!xi) { g_padDiag = "XINPUT9_1_0.dll not loaded"; return; }
    auto* target = GetProcAddress(xi, "XInputGetState");
    if (!target) { g_padDiag = "XInputGetState not exported"; return; }
    if (MH_Initialize() != MH_OK) { g_padDiag = "MH_Initialize failed"; return; }
    if (MH_CreateHook((LPVOID)target, (LPVOID)&HookXInputGetState, (LPVOID*)&g_origXInput) != MH_OK) {
        g_padDiag = "MH_CreateHook failed";
        return;
    }
    if (MH_EnableHook((LPVOID)target) != MH_OK) { g_padDiag = "MH_EnableHook failed"; return; }
    g_padDiag = "ok";
}

void ApplyPadView(float t) {
    const float pitch = kPadPMin + t * (kPadPMax - kPadPMin);
    g_pitch.store(pitch);
    g_dist.store(std::max(kPadDistMin, kPadDA + (pitch - kPadPA) * (kPadDB - kPadDA) / (kPadPB - kPadPA)));
}

void PollGamepad() {
    if (!g_origXInput) return;
    XINPUT_STATE st{};
    if (g_origXInput(0, &st) != ERROR_SUCCESS) return;
    const DWORD now = GetTickCount();
    const float dt = std::min(g_lastPadTick ? (now - g_lastPadTick) / 1000.0f : 0.016f, 0.1f);
    g_lastPadTick = now;
    const float rx = (float)st.Gamepad.sThumbRX / 32767.0f;
    const float ry = (float)st.Gamepad.sThumbRY / 32767.0f;
    const bool menuDown = (st.Gamepad.wButtons & XINPUT_GAMEPAD_START) != 0;
    const bool bDown = (st.Gamepad.wButtons & XINPUT_GAMEPAD_B) != 0;
    const bool escDown = (GetAsyncKeyState(VK_ESCAPE) & 0x8000) != 0;
    const bool mouseDown = ((GetAsyncKeyState(VK_LBUTTON) | GetAsyncKeyState(VK_RBUTTON)) & 0x8000) != 0;
    if ((menuDown && !g_menuWas) || (escDown && !g_escWas)) g_uiMode = !g_uiMode;
    if (bDown && !g_bWas && g_uiMode) g_uiMode = false;
    if (mouseDown && !g_mouseWas && g_uiMode) g_uiMode = false;   // clicking closes the menu
    g_menuWas = menuDown;
    g_bWas = bDown;
    g_escWas = escDown;
    g_mouseWas = mouseDown;
    if (g_enabled.load()) {
        bool changed = false;
        const float lx = (float)st.Gamepad.sThumbLX / 32767.0f;
        const float ly = (float)st.Gamepad.sThumbLY / 32767.0f;
        if (!g_uiMode && lx * lx + ly * ly > 0.15f * 0.15f) {   // forward-right: camera follows at half the right-stick speed
            const float ang = atan2f(lx, ly) * 57.2957795f;   // 0 = forward, clockwise
            if (ang >= 20.0f && ang <= 70.0f) {   // forward-right: clockwise, peak at 45, smoothstep
                const float d = 1.0f - fabsf(ang - 45.0f) / 25.0f;
                const float k = d * d * (3.0f - 2.0f * d);
                float yaw = g_yaw.load() + 70.0f * k * dt;
                yaw -= 360.0f * floorf((yaw + 180.0f) / 360.0f);
                g_yaw.store(yaw);
                changed = true;
            } else if (ang >= 110.0f && ang <= 160.0f) {   // back-right: counter-clockwise, peak at 135
                const float d = 1.0f - fabsf(ang - 135.0f) / 25.0f;
                const float k = d * d * (3.0f - 2.0f * d);
                float yaw = g_yaw.load() - 70.0f * k * dt;
                yaw -= 360.0f * floorf((yaw + 180.0f) / 360.0f);
                g_yaw.store(yaw);
                changed = true;
            } else if (ang >= -70.0f && ang <= -20.0f) {   // mirror: forward-left, counter-clockwise, peak at -45
                const float d = 1.0f - fabsf(ang + 45.0f) / 25.0f;
                const float k = d * d * (3.0f - 2.0f * d);
                float yaw = g_yaw.load() - 70.0f * k * dt;
                yaw -= 360.0f * floorf((yaw + 180.0f) / 360.0f);
                g_yaw.store(yaw);
                changed = true;
            } else if (ang >= -160.0f && ang <= -110.0f) {   // mirror: back-left, clockwise, peak at -135
                const float d = 1.0f - fabsf(ang + 135.0f) / 25.0f;
                const float k = d * d * (3.0f - 2.0f * d);
                float yaw = g_yaw.load() + 70.0f * k * dt;
                yaw -= 360.0f * floorf((yaw + 180.0f) / 360.0f);
                g_yaw.store(yaw);
                changed = true;
            }
        }
        if (fabsf(rx) > 0.15f) {
            float yaw = g_yaw.load() + rx * 140.0f * dt;
            yaw -= 360.0f * floorf((yaw + 180.0f) / 360.0f);
            g_yaw.store(yaw);
            changed = true;
        }
        if (fabsf(ry) > 0.15f) {   // the stick moves the knob
            const float t = std::clamp(g_padT.load() - ry * kPadRate * dt, 0.0f, 1.0f);
            g_padT.store(t);
            g_padArmed = true;
            ApplyPadView(t);
            changed = true;
        } else if (g_padArmed) {   // half-speed glide back into the rest window
            float t = g_padT.load();
            if (t < kPadHoldTMin) t = std::min(t + kPadRate * 0.5f * dt, kPadHoldTMin);
            else if (t > kPadHoldTMax) t = std::max(t - kPadRate * 0.5f * dt, kPadHoldTMax);
            g_padT.store(t);
            ApplyPadView(t);
            if (t >= kPadHoldTMin && t <= kPadHoldTMax) g_padArmed = false;
            changed = true;
        }
        if (changed) g_gen.fetch_add(1);
    }
    // calibration log: sample the current view every 1.5 s
    static DWORD lastPadLog = 0;
    if (g_ctx && now - lastPadLog > 1500) {
        lastPadLog = now;
        char b[128];
        snprintf(b, sizeof b, "pad: ry=%.2f t=%.3f pitch=%.1f abs=%.1f dist=%.1f cam0=%.1f",
                 ry, g_padT.load(), g_pitch.load(), g_camPitch0.load() + g_pitch.load(),
                 g_dist.load(), g_camPitch0.load());
        g_ctx->LogInfo(b);
    }
}

// Mouse hook + F12 polling. F12 runs outside the game thread, so it only logs.
DWORD WINAPI MouseThread(void*) {
    g_mouseHook = SetWindowsHookExW(WH_MOUSE_LL, MouseProc, g_self, 0);
    SetTimer(nullptr, 0, 10, nullptr);
    bool f12Was = false;
    MSG m;
    while (GetMessageW(&m, nullptr, 0, 0) > 0) {
        if (m.message == WM_TIMER) {
            PollGamepad();
            static bool wasEnabled = false;
            const bool nowEnabled = g_enabled.load();
            if (wasEnabled && !nowEnabled) ResetView();
            wasEnabled = nowEnabled;
            const bool f12 = GameFocused() && (GetAsyncKeyState(VK_F12) & 0x8000);
            if (f12 && !f12Was && g_ctx) g_ctx->LogInfo(Toggle());
            f12Was = f12;
            if (g_master.load() && !g_masterLogged.exchange(true) && g_ctx) {
                char b[96];
                snprintf(b, sizeof b, "3dcam: world camera %p (projection type %d)", (void*)g_master.load(), F<int32_t>(g_master.load(), C_TYPE));
                g_ctx->LogInfo(b);
            }
            continue;
        }
        DispatchMessageW(&m);
    }
    if (g_mouseHook) UnhookWindowsHookEx(g_mouseHook);
    return 0;
}

}  // namespace

static const PluginInfo g_info = {
    PluginInfoSize, D2RL_PLUGIN_API_VERSION, "d2r-3d-3dcam", "3dcam", "1.0.0", "Tandanu",
    "Perspective 3D camera with orbit, zoom, corrected targeting and shadow fit. Press F12 to enable.",
    PluginFlags::Shared | PluginFlags::NativeHooks, {0, 0, 0, 0},
};

D2RL_PLUGIN_EXPORT const PluginInfo* D2RLoaderGetPluginInfo() noexcept { return &g_info; }

D2RL_PLUGIN_EXPORT bool D2RLoaderLoadPlugin(const PluginContext* ctx) noexcept {
    g_ctx = ctx;
    if (!ctx) return true;
    g_base = ctx->exeBase ? ctx->exeBase : (uintptr_t)GetModuleHandleW(nullptr);
    GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT, (LPCWSTR)&Cmd3dcam, &g_self);
    const bool hc = memcmp((void*)(g_base + RVA_COPY_CALL), kSigCopyCall, sizeof kSigCopyCall) == 0 &&
                    ctx->InstallInlineHook(RVA_CAMCOPY, kSigCamCopy, sizeof kSigCamCopy, (void*)&HookCamCopy, (void**)&OrigCamCopy);
    const bool h1 = ctx->InstallInlineHook(RVA_GETPROJ, kSigGetProj, sizeof kSigGetProj, (void*)&HookGetProj, (void**)&OrigGetProj);
    const bool h2 = ctx->InstallInlineHook(RVA_VIEWREBUILD, kSigViewRebuild, sizeof kSigViewRebuild, (void*)&HookViewRebuild, (void**)&OrigViewRebuild);
    const bool h3 = ctx->InstallInlineHook(RVA_RAYBUILD, kSigRayBuild, sizeof kSigRayBuild, (void*)&HookRayBuild, (void**)&OrigRayBuild);
    g_hooksOk = hc && h1 && h2;
    char b[160];
    snprintf(b, sizeof b, "3dcam loaded: camCopy=%s getProj=%s viewRebuild=%s rayBuild=%s%s", hc ? "ok" : "FAIL", h1 ? "ok" : "FAIL", h2 ? "ok" : "FAIL", h3 ? "ok" : "FAIL",
             h3 ? "" : " (targeting + shadow fit unavailable)");
    ctx->LogInfo(b);
    g_buildVerts = (BuildVertsFn)(g_base + RVA_BUILD_VERTS);
    g_submitVerts = (SubmitVertsFn)(g_base + RVA_SUBMIT_VERTS);
    const bool ha1 = ctx->InstallInlineHook(RVA_ARMAP_TILES, kSigArmapTiles, sizeof kSigArmapTiles, (void*)&HookArmapTiles, (void**)&OrigArmapTiles);
    const bool ha2 = ctx->InstallInlineHook(RVA_ARMAP_MARKER, kSigArmapMarker, sizeof kSigArmapMarker, (void*)&HookArmapMarker, (void**)&OrigArmapMarker);
    const bool ha3 = ctx->InstallInlineHook(RVA_APPEND_CMD, kSigAppendCmd, sizeof kSigAppendCmd, (void*)&HookAppendCmd, (void**)&OrigAppendCmd);
    const bool ha4 = ctx->InstallInlineHook(RVA_SPRITE_QUAD, kSigSpriteQuad, sizeof kSigSpriteQuad, (void*)&HookSpriteQuad, (void**)&OrigSpriteQuad);
    char ab[200];
    snprintf(ab, sizeof ab, "3dcam automap: tiles=%s marker=%s append=%s quad=%s", ha1 ? "ok" : "FAIL", ha2 ? "ok" : "FAIL",
             ha3 ? "ok" : "FAIL", ha4 ? "ok" : "FAIL");
    ctx->LogInfo(ab);
    InstallGamepadHook();
    char pb[128];
    snprintf(pb, sizeof pb, "3dcam: gamepad hook %s (%s)", g_origXInput ? "installed" : "NOT installed", g_padDiag);
    ctx->LogInfo(pb);
    if (HANDLE h = CreateThread(nullptr, 0, MouseThread, nullptr, 0, &g_mouseThreadId)) CloseHandle(h);
    if (!ctx->RegisterConsoleCommand("3dcam", &Cmd3dcam, "3dcam - switch the perspective 3D camera on/off")) ctx->LogError("3dcam: could not register the console command");
    return true;
}

D2RL_PLUGIN_EXPORT void D2RLoaderUnloadPlugin() noexcept {
    g_enabled.store(false);
    if (g_mouseThreadId) PostThreadMessageW(g_mouseThreadId, WM_QUIT, 0, 0);
    g_ctx = nullptr;
}
