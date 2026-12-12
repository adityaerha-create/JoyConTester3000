#include <switch.h>
#include <SDL2/SDL.h>
#include <SDL2/SDL_image.h>
#include <SDL2/SDL_ttf.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <array>
#include <algorithm>
#include <string>
#include <unordered_map>

// Copyright (c) 2026 Seiya - Original Author Signature
__attribute__((used, section(".rodata")))
static const unsigned char SEIYA_BUILD_FINGERPRINT[20] = {
    0x09, 0x1F, 0x13, 0x03, 0x1B, 0x60, 0x60, 0x10, 0x19, 0x0E,
    0x69, 0x6A, 0x6A, 0x6A, 0x60, 0x60, 0x68, 0x6A, 0x68, 0x6C
};

constexpr float PI = 3.14159265f;
constexpr int SECTORS = 36;
constexpr int MAX_EXT_SLOTS = 4;

constexpr HidNpadIdType EXT_NPAD_IDS[MAX_EXT_SLOTS] = {
    HidNpadIdType_No1,
    HidNpadIdType_No2,
    HidNpadIdType_No3,
    HidNpadIdType_No4
};

constexpr u64 LEFT_JOYCON_MASK =
    HidNpadButton_Left | HidNpadButton_Up | HidNpadButton_Right | HidNpadButton_Down |
    HidNpadButton_L | HidNpadButton_ZL | HidNpadButton_StickL | HidNpadButton_Minus |
    HidNpadButton_LeftSL | HidNpadButton_LeftSR;

constexpr u64 RIGHT_JOYCON_MASK =
    HidNpadButton_A | HidNpadButton_B | HidNpadButton_X | HidNpadButton_Y |
    HidNpadButton_R | HidNpadButton_ZR | HidNpadButton_StickR | HidNpadButton_Plus |
    HidNpadButton_RightSL | HidNpadButton_RightSR;

SDL_Texture* loadAssetTexture(SDL_Renderer* renderer, const char* filename) {
    char sdPath[160];
    std::snprintf(sdPath, sizeof(sdPath), "sdmc:/switch/JoyConTester3000/assets/%s", filename);
    SDL_Texture* tex = IMG_LoadTexture(renderer, sdPath);
    if (tex) return tex;

    char romPath[160];
    std::snprintf(romPath, sizeof(romPath), "romfs:/%s", filename);
    return IMG_LoadTexture(renderer, romPath);
}

TTF_Font* loadAssetFont(const char* filename, int ptSize) {
    char sdPath[160];
    std::snprintf(sdPath, sizeof(sdPath), "sdmc:/switch/JoyConTester3000/assets/%s", filename);
    TTF_Font* f = TTF_OpenFont(sdPath, ptSize);
    if (f) return f;

    char romPath[160];
    std::snprintf(romPath, sizeof(romPath), "romfs:/%s", filename);
    return TTF_OpenFont(romPath, ptSize);
}

inline float easeOutCubic(float t) {
    float c = std::clamp(t, 0.0f, 1.0f);
    float inv = 1.0f - c;
    return 1.0f - inv * inv * inv;
}

inline float easeInCubic(float t) {
    float c = std::clamp(t, 0.0f, 1.0f);
    return c * c * c;
}

inline float expSmoothingFactor(float dtSec, float speed) {
    return 1.0f - std::exp(-std::max(0.0f, dtSec) * speed);
}

struct StickMetrics {
    std::array<float, SECTORS> maxRadius{};
    float avgCircularityError = 0.0f;
    int activeSectors = 0;

    void reset() {
        maxRadius.fill(0.0f);
        avgCircularityError = 0.0f;
        activeSectors = 0;
    }

    void update(float nx, float ny) {
        float mag = std::sqrt(nx * nx + ny * ny);
        if (mag < 0.70f) return;

        float angle = std::atan2(ny, nx);
        if (angle < 0.0f) angle += 2.0f * PI;
        int sector = static_cast<int>((angle / (2.0f * PI)) * SECTORS) % SECTORS;

        if (mag > maxRadius[sector]) {
            maxRadius[sector] = mag;
        }

        float sumError = 0.0f;
        int count = 0;
        for (int i = 0; i < SECTORS; i++) {
            if (maxRadius[i] > 0.0f) {
                sumError += std::fabs(1.0f - maxRadius[i]);
                count++;
            }
        }
        activeSectors = count;
        avgCircularityError = (count > 0) ? (sumError / count) * 100.0f : 0.0f;
    }
};

// Fixed-size ring buffer for stick snap-back ghost trail (zero dynamic allocations)
class StickTrailTracker {
public:
    static constexpr size_t TRAIL_LEN = 8;

    struct Point {
        float nx = 0.0f;
        float ny = 0.0f;
    };

    void reset() {
        m_points.fill(Point{0.0f, 0.0f});
        m_count = 0;
        m_head = 0;
        m_accumMs = 0.0f;
    }

    void update(float nx, float ny, float dtMs) {
        m_accumMs += dtMs;
        if (m_count == 0) {
            push(nx, ny);
            m_accumMs = 0.0f;
            return;
        }

        if (m_accumMs >= 14.0f) {
            push(nx, ny);
            m_accumMs = 0.0f;
        }
    }

    size_t count() const { return m_count; }

    Point getOrdered(size_t ageIdx) const {
        if (m_count == 0 || ageIdx >= m_count) return Point{0.0f, 0.0f};
        size_t start = (m_head + TRAIL_LEN - m_count) % TRAIL_LEN;
        return m_points[(start + ageIdx) % TRAIL_LEN];
    }

private:
    void push(float nx, float ny) {
        m_points[m_head] = Point{nx, ny};
        m_head = (m_head + 1) % TRAIL_LEN;
        if (m_count < TRAIL_LEN) {
            m_count++;
        }
    }

    std::array<Point, TRAIL_LEN> m_points{};
    size_t m_count = 0;
    size_t m_head = 0;
    float m_accumMs = 0.0f;
};

class StickDriftTracker {
public:
    static constexpr float REST_ZONE_THRESH  = 0.35f;
    static constexpr float DRIFT_DEAD_THRESH = 3.0f;
    static constexpr float MOTIONLESS_SPEED  = 0.0045f;
    static constexpr float SETTLE_TIME_MS    = 850.0f;

    void reset() {
        m_stationaryMs = 0.0f;
        m_isSettled = false;
        m_settledPct = 0.0f;
        m_avgNx = 0.0f;
        m_avgNy = 0.0f;
        m_prevNx = 0.0f;
        m_prevNy = 0.0f;
        m_hasPrev = false;

        m_jitterWindowMs = 0.0f;
        m_jitterReversals = 0;
        m_jitterPeakPct = 0.0f;
        m_prevVx = 0.0f;
        m_prevVy = 0.0f;
    }

    void update(float nx, float ny, float dtMs) {
        if (!m_hasPrev) {
            m_prevNx = nx;
            m_prevNy = ny;
            m_avgNx = nx;
            m_avgNy = ny;
            m_hasPrev = true;
            return;
        }

        float dx = nx - m_prevNx;
        float dy = ny - m_prevNy;
        float stepDist = std::sqrt(dx * dx + dy * dy);
        float speedPerFrame = (dtMs > 0.5f) ? (stepDist * (16.67f / dtMs)) : stepDist;
        float mag = std::sqrt(nx * nx + ny * ny);

        if (mag < REST_ZONE_THRESH && speedPerFrame < MOTIONLESS_SPEED) {
            if (m_stationaryMs == 0.0f) {
                m_avgNx = nx;
                m_avgNy = ny;
            } else {
                m_avgNx = m_avgNx * 0.85f + nx * 0.15f;
                m_avgNy = m_avgNy * 0.85f + ny * 0.15f;
            }
            m_stationaryMs += dtMs;
            if (m_stationaryMs >= SETTLE_TIME_MS) {
                m_isSettled = true;
                m_settledPct = std::sqrt(m_avgNx * m_avgNx + m_avgNy * m_avgNy) * 100.0f;
            }
        } else {
            m_stationaryMs = 0.0f;
            m_isSettled = false;
        }

        if (mag >= REST_ZONE_THRESH || speedPerFrame > 0.065f) {
            m_jitterWindowMs = 0.0f;
            m_jitterReversals = 0;
            m_jitterPeakPct = 0.0f;
            m_prevVx = 0.0f;
            m_prevVy = 0.0f;
        } else {
            m_jitterWindowMs += dtMs;
            if (stepDist > 0.010f) {
                if ((m_prevVx != 0.0f || m_prevVy != 0.0f) && (dx * m_prevVx + dy * m_prevVy < 0.0f)) {
                    m_jitterReversals++;
                    float pct = mag * 100.0f;
                    if (pct > m_jitterPeakPct) m_jitterPeakPct = pct;
                }
                m_prevVx = dx;
                m_prevVy = dy;
            }
            if (m_jitterWindowMs >= 1500.0f) {
                m_jitterWindowMs = 1000.0f;
                m_jitterReversals = std::max(0, m_jitterReversals - 2);
                if (m_jitterReversals == 0) m_jitterPeakPct = 0.0f;
            }
        }

        m_prevNx = nx;
        m_prevNy = ny;
    }

    bool isSettled() const { return m_isSettled; }
    float settledPct() const { return m_settledPct; }
    bool hasJitterDrift() const { return m_jitterReversals >= 5 && m_jitterPeakPct >= DRIFT_DEAD_THRESH; }
    float jitterPeakPct() const { return m_jitterPeakPct; }

    bool isDriftingNow() const {
        if (m_isSettled && m_settledPct >= DRIFT_DEAD_THRESH) return true;
        if (hasJitterDrift()) return true;
        return false;
    }

    int recommendedDeadzonePct() const {
        float activeDrift = 0.0f;
        if (m_isSettled && m_settledPct >= DRIFT_DEAD_THRESH) {
            activeDrift = m_settledPct;
        } else if (hasJitterDrift()) {
            activeDrift = m_jitterPeakPct;
        }
        if (activeDrift < DRIFT_DEAD_THRESH) return 0;
        return std::min(40, static_cast<int>(std::ceil(activeDrift)) + 2);
    }

private:
    float m_stationaryMs = 0.0f;
    bool  m_isSettled = false;
    float m_settledPct = 0.0f;
    float m_avgNx = 0.0f;
    float m_avgNy = 0.0f;
    float m_prevNx = 0.0f;
    float m_prevNy = 0.0f;
    bool  m_hasPrev = false;

    float m_jitterWindowMs = 0.0f;
    int   m_jitterReversals = 0;
    float m_jitterPeakPct = 0.0f;
    float m_prevVx = 0.0f;
    float m_prevVy = 0.0f;
};

class StickTravelTracker {
public:
    enum class State {
        AtCenter,
        MovingOut,
        MidHold,
        AtEdge,
        Returning
    };

    static constexpr float CENTER_THRESH = 0.12f;
    static constexpr float EDGE_THRESH   = 0.88f;
    static constexpr size_t MAX_SAMPLES  = 10;

    void reset() {
        m_state = State::AtCenter;
        m_tLeaveCenterNs = 0;
        m_tLeaveEdgeNs = 0;
        m_lastOutMs = -1.0f;
        m_lastReturnMs = -1.0f;
        m_avgReturnMs = 0.0f;
        m_minReturnMs = 0.0f;
        m_maxReturnMs = 0.0f;
        m_spreadMs = 0.0f;
        m_stallCount = 0;
        m_stalledNow = false;
        m_samples.fill(0.0f);
        m_sampleCount = 0;
        m_sampleHead = 0;
        m_prevBadgeState = 0;
        m_badgePulse = 0.0f;
    }

    void update(float nx, float ny, float dtSec) {
        float mag = std::sqrt(nx * nx + ny * ny);
        u64 nowNs = armTicksToNs(armGetSystemTick());

        switch (m_state) {
            case State::AtCenter:
                if (mag > CENTER_THRESH) {
                    m_state = State::MovingOut;
                    m_tLeaveCenterNs = nowNs;
                }
                break;

            case State::MovingOut: {
                float elapsedMs = static_cast<float>(nowNs - m_tLeaveCenterNs) / 1000000.0f;
                if (mag >= EDGE_THRESH) {
                    m_lastOutMs = elapsedMs;
                    m_state = State::AtEdge;
                } else if (mag <= CENTER_THRESH) {
                    m_state = State::AtCenter;
                } else if (elapsedMs > 2000.0f) {
                    m_state = State::MidHold;
                }
                break;
            }

            case State::MidHold:
                if (mag >= EDGE_THRESH) {
                    m_state = State::AtEdge;
                } else if (mag <= CENTER_THRESH) {
                    m_state = State::AtCenter;
                    m_stalledNow = false;
                }
                break;

            case State::AtEdge:
                if (mag < EDGE_THRESH) {
                    m_state = State::Returning;
                    m_tLeaveEdgeNs = nowNs;
                    m_stalledNow = false;
                }
                break;

            case State::Returning: {
                float elapsedMs = static_cast<float>(nowNs - m_tLeaveEdgeNs) / 1000000.0f;
                if (mag <= CENTER_THRESH) {
                    m_lastReturnMs = elapsedMs;
                    recordReturnSample(elapsedMs);
                    m_stalledNow = false;
                    m_state = State::AtCenter;
                } else if (mag >= EDGE_THRESH && elapsedMs > 60.0f) {
                    m_state = State::AtEdge;
                } else if (elapsedMs > 500.0f) {
                    m_stallCount++;
                    m_stalledNow = true;
                    m_state = State::MidHold;
                }
                break;
            }
        }

        int curBadge = currentBadgeState();
        if (curBadge != m_prevBadgeState) {
            m_badgePulse = 1.0f;
            m_prevBadgeState = curBadge;
        } else if (m_badgePulse > 0.0f) {
            m_badgePulse *= std::exp(-dtSec * 4.5f);
            if (m_badgePulse < 0.005f) m_badgePulse = 0.0f;
        }
    }

    int currentBadgeState() const {
        if (m_stalledNow || m_stallCount > 0) return 5;
        if (m_sampleCount >= 2 && m_spreadMs >= 45.0f) return 4;
        if (m_sampleCount >= 1 && m_avgReturnMs >= 85.0f) return 3;
        if (m_sampleCount >= 3) return 2;
        if (m_sampleCount > 0) return 1;
        return 0;
    }

    float badgePulse() const { return m_badgePulse; }
    float lastOutMs() const { return m_lastOutMs; }
    float lastReturnMs() const { return m_lastReturnMs; }
    float avgReturnMs() const { return m_avgReturnMs; }
    float spreadMs() const { return m_spreadMs; }
    int sampleCount() const { return static_cast<int>(m_sampleCount); }
    int stallCount() const { return m_stallCount; }
    bool isStalledNow() const { return m_stalledNow; }

private:
    void recordReturnSample(float ms) {
        m_samples[m_sampleHead] = ms;
        m_sampleHead = (m_sampleHead + 1) % MAX_SAMPLES;
        if (m_sampleCount < MAX_SAMPLES) {
            m_sampleCount++;
        }

        float sum = 0.0f;
        float minV = m_samples[0];
        float maxV = m_samples[0];
        for (size_t i = 0; i < m_sampleCount; i++) {
            float v = m_samples[i];
            sum += v;
            if (v < minV) minV = v;
            if (v > maxV) maxV = v;
        }
        m_avgReturnMs = sum / static_cast<float>(m_sampleCount);
        m_minReturnMs = minV;
        m_maxReturnMs = maxV;
        m_spreadMs = maxV - minV;
    }

    State m_state = State::AtCenter;
    u64 m_tLeaveCenterNs = 0;
    u64 m_tLeaveEdgeNs = 0;
    float m_lastOutMs = -1.0f;
    float m_lastReturnMs = -1.0f;
    float m_avgReturnMs = 0.0f;
    float m_minReturnMs = 0.0f;
    float m_maxReturnMs = 0.0f;
    float m_spreadMs = 0.0f;
    int m_stallCount = 0;
    bool m_stalledNow = false;
    std::array<float, MAX_SAMPLES> m_samples{};
    size_t m_sampleCount = 0;
    size_t m_sampleHead = 0;
    int m_prevBadgeState = 0;
    float m_badgePulse = 0.0f;
};

class PollingMonitor {
public:
    void reset() {
        m_lastSampleNum = 0;
        m_hasSample = false;
        m_packetCount = 0;
        m_elapsedMs = 0.0f;
        m_hz = 0;
        m_activeUpdates = 0;
    }

    void update(u64 sampleNum, bool inputChanged, float dtMs) {
        m_elapsedMs += dtMs;
        if (sampleNum != 0) {
            if (m_hasSample && sampleNum > m_lastSampleNum) {
                u64 delta = std::min<u64>(sampleNum - m_lastSampleNum, 16);
                m_packetCount += static_cast<int>(delta);
            } else if (!m_hasSample) {
                m_packetCount += 1;
            }
            m_lastSampleNum = sampleNum;
            m_hasSample = true;
        } else if (inputChanged) {
            m_activeUpdates++;
        }

        if (m_elapsedMs >= 1000.0f) {
            float sec = m_elapsedMs / 1000.0f;
            if (m_hasSample) {
                m_hz = static_cast<int>(std::round(m_packetCount / sec));
            } else if (m_activeUpdates > 0) {
                m_hz = static_cast<int>(std::round(m_activeUpdates / sec));
            } else {
                m_hz = 0;
            }
            m_packetCount = 0;
            m_activeUpdates = 0;
            m_elapsedMs = 0.0f;
        }
    }

    int hz() const { return m_hz; }

private:
    u64   m_lastSampleNum = 0;
    bool  m_hasSample = false;
    int   m_packetCount = 0;
    int   m_activeUpdates = 0;
    float m_elapsedMs = 0.0f;
    int   m_hz = 0;
};

struct InputEventEntry {
    char label[12];
    float gapMs;
    bool chatter;
};

// Fixed-size array with slide-shift & newest-pill fade animation (zero dynamic allocations)
class InputHistoryTracker {
public:
    static constexpr size_t MAX_ITEMS = 6;
    static constexpr float CHATTER_THRESH_MS = 40.0f;

    struct BtnDef {
        u64 mask;
        const char* name;
    };

    static constexpr std::array<BtnDef, 20> BUTTONS{{
        {HidNpadButton_A,       "A"},
        {HidNpadButton_B,       "B"},
        {HidNpadButton_X,       "X"},
        {HidNpadButton_Y,       "Y"},
        {HidNpadButton_Up,      "UP"},
        {HidNpadButton_Down,    "DN"},
        {HidNpadButton_Left,    "LT"},
        {HidNpadButton_Right,   "RT"},
        {HidNpadButton_L,       "L"},
        {HidNpadButton_R,       "R"},
        {HidNpadButton_ZL,      "ZL"},
        {HidNpadButton_ZR,      "ZR"},
        {HidNpadButton_LeftSL,  "L-SL"},
        {HidNpadButton_LeftSR,  "L-SR"},
        {HidNpadButton_RightSL, "R-SL"},
        {HidNpadButton_RightSR, "R-SR"},
        {HidNpadButton_Plus,    "+"},
        {HidNpadButton_Minus,   "-"},
        {HidNpadButton_StickL,  "L3"},
        {HidNpadButton_StickR,  "R3"}
    }};

    void reset() {
        m_lastPressNs.fill(0);
        m_count = 0;
        m_chatterCount = 0;
        m_slideOffset = 0.0f;
    }

    void update(u64 kDown, float dtSec) {
        if (m_slideOffset > 0.0f) {
            m_slideOffset *= std::exp(-dtSec * 20.0f);
            if (m_slideOffset < 0.005f) m_slideOffset = 0.0f;
        }

        if (kDown == 0) return;
        u64 nowNs = armTicksToNs(armGetSystemTick());

        for (size_t i = 0; i < BUTTONS.size(); i++) {
            if ((kDown & BUTTONS[i].mask) != 0) {
                float gapMs = -1.0f;
                if (m_lastPressNs[i] > 0) {
                    gapMs = static_cast<float>(nowNs - m_lastPressNs[i]) / 1000000.0f;
                }
                m_lastPressNs[i] = nowNs;

                bool isChatter = (gapMs > 0.0f && gapMs < CHATTER_THRESH_MS);
                if (isChatter) {
                    m_chatterCount++;
                }

                InputEventEntry entry{};
                std::snprintf(entry.label, sizeof(entry.label), "%s", BUTTONS[i].name);
                entry.gapMs = gapMs;
                entry.chatter = isChatter;

                size_t limit = std::min(m_count, MAX_ITEMS - 1);
                for (size_t j = limit; j > 0; j--) {
                    m_entries[j] = m_entries[j - 1];
                }
                m_entries[0] = entry;
                if (m_count < MAX_ITEMS) {
                    m_count++;
                }
                m_slideOffset = 1.0f;
            }
        }
    }

    size_t count() const { return m_count; }
    const InputEventEntry& entry(size_t idx) const { return m_entries[idx]; }
    int chatterCount() const { return m_chatterCount; }
    float slideOffset() const { return m_slideOffset; }

private:
    std::array<u64, 20> m_lastPressNs{};
    std::array<InputEventEntry, MAX_ITEMS> m_entries{};
    size_t m_count = 0;
    int m_chatterCount = 0;
    float m_slideOffset = 0.0f;
};

class NfcScanner {
public:
    void init() {
        m_serviceOk = R_SUCCEEDED(nfcInitialize(NfcServiceType_User));
    }

    void shutdown() {
        stopScan();
        if (m_serviceOk) {
            nfcExit();
            m_serviceOk = false;
        }
    }

    void toggleScan() {
        if (!m_serviceOk) {
            std::snprintf(m_statusText, sizeof(m_statusText), "NFC: Service Unavailable");
            return;
        }
        if (m_scanning) {
            stopScan();
        } else {
            startScan();
        }
    }

    void stopScan() {
        if (m_scanning && m_hasHandle) {
            nfcStopDetection(&m_handle);
        }
        m_scanning = false;
        m_hasHandle = false;
        if (!m_tagDetected) {
            std::snprintf(m_statusText, sizeof(m_statusText), "NFC: Idle (Tap to Scan)");
        }
    }

    void update() {
        if (!m_serviceOk || !m_scanning || !m_hasHandle) return;

        NfcDeviceState state = NfcDeviceState_Initialized;
        if (R_FAILED(nfcGetDeviceState(&m_handle, &state))) {
            stopScan();
            std::snprintf(m_statusText, sizeof(m_statusText), "NFC: Reader Lost");
            return;
        }

        if (state == NfcDeviceState_TagFound || state == NfcDeviceState_TagMounted) {
            NfcTagInfo info{};
            if (R_SUCCEEDED(nfcGetTagInfo(&m_handle, &info)) && info.uid.uid_length > 0) {
                char uidStr[40] = {0};
                int pos = 0;
                int len = std::min<int>(info.uid.uid_length, 7);
                for (int i = 0; i < len && pos < 34; i++) {
                    pos += std::snprintf(uidStr + pos, sizeof(uidStr) - pos,
                                         (i == 0) ? "%02X" : ":%02X", info.uid.uid[i]);
                }
                std::snprintf(m_statusText, sizeof(m_statusText), "TAG: %s", uidStr);
                m_tagDetected = true;
                nfcStopDetection(&m_handle);
                m_scanning = false;
                m_hasHandle = false;
            }
        }
    }

    bool isScanning() const { return m_scanning; }
    bool isTagDetected() const { return m_tagDetected; }
    const char* statusText() const { return m_statusText; }

private:
    void startScan() {
        m_tagDetected = false;
        NfcDeviceHandle handles[4]{};
        s32 count = 0;
        if (R_FAILED(nfcListDevices(&count, handles, 4)) || count <= 0) {
            m_scanning = false;
            m_hasHandle = false;
            std::snprintf(m_statusText, sizeof(m_statusText), "NFC: No Reader Found");
            return;
        }

        m_handle = handles[0];
        if (R_FAILED(nfcStartDetection(&m_handle, NfcProtocol_All))) {
            m_scanning = false;
            m_hasHandle = false;
            std::snprintf(m_statusText, sizeof(m_statusText), "NFC: Reader Busy / Error");
            return;
        }

        m_hasHandle = true;
        m_scanning = true;
        std::snprintf(m_statusText, sizeof(m_statusText), "Scanning... Hold Tag on R");
    }

    bool m_serviceOk = false;
    bool m_scanning = false;
    bool m_hasHandle = false;
    bool m_tagDetected = false;
    NfcDeviceHandle m_handle{};
    char m_statusText[64] = "NFC: Idle (Tap to Scan)";
};

struct CachedText {
    SDL_Texture* tex = nullptr;
    int w = 0;
    int h = 0;
};

// Always caches opaque glyphs and applies runtime alpha via SDL_SetTextureAlphaMod
// so fade animations never churn the 384-entry cache.
class TextRenderer {
public:
    void init(SDL_Renderer* renderer, TTF_Font* regular, TTF_Font* small) {
        m_renderer = renderer;
        m_fontReg = regular;
        m_fontSmall = small ? small : regular;
    }

    void drawCentered(bool useSmall, const char* text, int cx, int y, SDL_Color color, Uint8 alpha = 255) {
        const CachedText* item = getOrCreate(useSmall, text, color);
        if (!item) return;
        SDL_SetTextureAlphaMod(item->tex, alpha);
        SDL_Rect dst = {cx - (item->w / 2), y, item->w, item->h};
        SDL_RenderCopy(m_renderer, item->tex, nullptr, &dst);
    }

    void drawLeft(bool useSmall, const char* text, int x, int y, SDL_Color color, Uint8 alpha = 255) {
        const CachedText* item = getOrCreate(useSmall, text, color);
        if (!item) return;
        SDL_SetTextureAlphaMod(item->tex, alpha);
        SDL_Rect dst = {x, y, item->w, item->h};
        SDL_RenderCopy(m_renderer, item->tex, nullptr, &dst);
    }

    void drawRight(bool useSmall, const char* text, int rightX, int y, SDL_Color color, Uint8 alpha = 255) {
        const CachedText* item = getOrCreate(useSmall, text, color);
        if (!item) return;
        SDL_SetTextureAlphaMod(item->tex, alpha);
        SDL_Rect dst = {rightX - item->w, y, item->w, item->h};
        SDL_RenderCopy(m_renderer, item->tex, nullptr, &dst);
    }

    void drawVertical(bool useSmall, const char* text, int cx, int cy, double angleDeg, SDL_Color color, Uint8 alpha = 255) {
        const CachedText* item = getOrCreate(useSmall, text, color);
        if (!item) return;
        SDL_SetTextureAlphaMod(item->tex, alpha);
        SDL_Rect dst = {cx - (item->w / 2), cy - (item->h / 2), item->w, item->h};
        SDL_RenderCopyEx(m_renderer, item->tex, nullptr, &dst, angleDeg, nullptr, SDL_FLIP_NONE);
    }

    void clear() {
        for (auto& kv : m_cache) {
            if (kv.second.tex) {
                SDL_DestroyTexture(kv.second.tex);
            }
        }
        m_cache.clear();
    }

    ~TextRenderer() {
        clear();
    }

private:
    const CachedText* getOrCreate(bool useSmall, const char* text, SDL_Color color) {
        TTF_Font* font = useSmall ? m_fontSmall : m_fontReg;
        if (!font || !text || text[0] == '\0') return nullptr;

        char prefix[24];
        std::snprintf(prefix, sizeof(prefix), "%d|%02x%02x%02x|",
                      useSmall ? 1 : 0, color.r, color.g, color.b);
        std::string key(prefix);
        key += text;

        auto it = m_cache.find(key);
        if (it == m_cache.end()) {
            if (m_cache.size() >= 384) {
                clear();
            }
            SDL_Color opaque{color.r, color.g, color.b, 255};
            SDL_Surface* surf = TTF_RenderUTF8_Blended(font, text, opaque);
            if (!surf) return nullptr;
            SDL_Texture* tex = SDL_CreateTextureFromSurface(m_renderer, surf);
            CachedText entry{tex, surf->w, surf->h};
            SDL_FreeSurface(surf);
            if (!tex) return nullptr;
            SDL_SetTextureBlendMode(tex, SDL_BLENDMODE_BLEND);
            it = m_cache.emplace(std::move(key), entry).first;
        }
        return &it->second;
    }

    SDL_Renderer* m_renderer = nullptr;
    TTF_Font* m_fontReg = nullptr;
    TTF_Font* m_fontSmall = nullptr;
    std::unordered_map<std::string, CachedText> m_cache;
};

class CircleCache {
public:
    void init(SDL_Renderer* renderer) {
        m_renderer = renderer;
        m_filledTex = createCircleTexture(renderer, 64, true, 0);
        m_outlineTex = createCircleTexture(renderer, 64, false, 2);
    }

    void drawFilled(int cx, int cy, int radius, SDL_Color color) const {
        if (!m_filledTex || radius <= 0) return;
        SDL_SetTextureColorMod(m_filledTex, color.r, color.g, color.b);
        SDL_SetTextureAlphaMod(m_filledTex, color.a);
        SDL_Rect dst = {cx - radius, cy - radius, radius * 2, radius * 2};
        SDL_RenderCopy(m_renderer, m_filledTex, nullptr, &dst);
    }

    void drawOutline(int cx, int cy, int radius, SDL_Color color) const {
        if (!m_outlineTex || radius <= 0) return;
        SDL_SetTextureColorMod(m_outlineTex, color.r, color.g, color.b);
        SDL_SetTextureAlphaMod(m_outlineTex, color.a);
        SDL_Rect dst = {cx - radius, cy - radius, radius * 2, radius * 2};
        SDL_RenderCopy(m_renderer, m_outlineTex, nullptr, &dst);
    }

    void clear() {
        if (m_filledTex) { SDL_DestroyTexture(m_filledTex); m_filledTex = nullptr; }
        if (m_outlineTex) { SDL_DestroyTexture(m_outlineTex); m_outlineTex = nullptr; }
    }

    ~CircleCache() {
        clear();
    }

private:
    static SDL_Texture* createCircleTexture(SDL_Renderer* renderer, int radius, bool filled, int thickness) {
        int diam = radius * 2 + 2;
        SDL_Surface* surf = SDL_CreateRGBSurfaceWithFormat(0, diam, diam, 32, SDL_PIXELFORMAT_RGBA8888);
        if (!surf) return nullptr;

        SDL_LockSurface(surf);
        auto* pixels = static_cast<Uint32*>(surf->pixels);
        int pitchPixels = surf->pitch / 4;
        float center = diam * 0.5f;

        for (int y = 0; y < diam; y++) {
            for (int x = 0; x < diam; x++) {
                float dx = (x + 0.5f) - center;
                float dy = (y + 0.5f) - center;
                float dist = std::sqrt(dx * dx + dy * dy);
                float alpha = 0.0f;

                if (filled) {
                    if (dist <= radius - 1.0f) alpha = 1.0f;
                    else if (dist < radius) alpha = radius - dist;
                } else {
                    float outer = static_cast<float>(radius);
                    float inner = static_cast<float>(radius - thickness);
                    if (dist >= inner && dist <= outer - 1.0f) alpha = 1.0f;
                    else if (dist > outer - 1.0f && dist < outer) alpha = outer - dist;
                    else if (dist > inner - 1.0f && dist < inner) alpha = dist - (inner - 1.0f);
                }

                Uint8 a = static_cast<Uint8>(std::clamp(alpha, 0.0f, 1.0f) * 255.0f);
                pixels[y * pitchPixels + x] = SDL_MapRGBA(surf->format, 255, 255, 255, a);
            }
        }
        SDL_UnlockSurface(surf);

        SDL_Texture* tex = SDL_CreateTextureFromSurface(renderer, surf);
        SDL_FreeSurface(surf);
        if (tex) {
            SDL_SetTextureBlendMode(tex, SDL_BLENDMODE_BLEND);
        }
        return tex;
    }

    SDL_Renderer* m_renderer = nullptr;
    SDL_Texture* m_filledTex = nullptr;
    SDL_Texture* m_outlineTex = nullptr;
};

class GlowCache {
public:
    void init(SDL_Renderer* renderer) {
        m_renderer = renderer;

        m_circleGlow = loadCustomGlow(renderer, "glow_circle.png");
        if (m_circleGlow) {
            m_customCircle = true;
        } else {
            m_circleGlow = createRadialGlowTexture(renderer, 128, 0.88f, 2.1f);
        }

        m_stickGlow = loadCustomGlow(renderer, "glow_stick.png");
        if (m_stickGlow) {
            m_customStick = true;
        } else {
            m_stickGlow = createRadialGlowTexture(renderer, 160, 0.88f, 2.1f);
        }

        m_boxGlow = loadCustomGlow(renderer, "glow_box.png");
        if (m_boxGlow) {
            m_customBox = true;
        } else {
            m_boxGlow = createBoxGlowTexture(renderer, 256, 96, 0.85f, 2.1f);
        }
    }

    static SDL_Texture* loadCustomGlow(SDL_Renderer* renderer, const char* filename) {
        SDL_Texture* tex = loadAssetTexture(renderer, filename);
        if (tex) {
            SDL_SetTextureBlendMode(tex, SDL_BLENDMODE_ADD);
        }
        return tex;
    }

    void drawCircleGlow(int cx, int cy, int baseRadius, float intensity, SDL_Color color) const {
        if (!m_circleGlow || intensity <= 0.01f) return;
        float clamped = std::clamp(intensity, 0.0f, 1.0f);

        if (m_customCircle) {
            int haloRadius = baseRadius + 24;
            SDL_SetTextureColorMod(m_circleGlow, color.r, color.g, color.b);
            SDL_SetTextureAlphaMod(m_circleGlow, static_cast<Uint8>(255.0f * clamped));
            SDL_Rect dst = {cx - haloRadius, cy - haloRadius, haloRadius * 2, haloRadius * 2};
            SDL_RenderCopy(m_renderer, m_circleGlow, nullptr, &dst);
            return;
        }

        int haloRadius = baseRadius + static_cast<int>(18.0f * (0.75f + 0.25f * clamped));
        SDL_SetTextureColorMod(m_circleGlow, color.r, color.g, color.b);
        SDL_SetTextureAlphaMod(m_circleGlow, static_cast<Uint8>(245.0f * clamped));
        SDL_Rect dst = {cx - haloRadius, cy - haloRadius, haloRadius * 2, haloRadius * 2};
        SDL_RenderCopy(m_renderer, m_circleGlow, nullptr, &dst);
    }

    void drawStickGlow(int cx, int cy, int baseRadius, float intensity, SDL_Color color) const {
        if (!m_stickGlow || intensity <= 0.01f) return;
        float clamped = std::clamp(intensity, 0.0f, 1.0f);

        if (m_customStick) {
            int haloRadius = baseRadius + 30;
            SDL_SetTextureColorMod(m_stickGlow, color.r, color.g, color.b);
            SDL_SetTextureAlphaMod(m_stickGlow, static_cast<Uint8>(255.0f * clamped));
            SDL_Rect dst = {cx - haloRadius, cy - haloRadius, haloRadius * 2, haloRadius * 2};
            SDL_RenderCopy(m_renderer, m_stickGlow, nullptr, &dst);
            return;
        }

        int haloRadius = baseRadius + static_cast<int>(20.0f * (0.75f + 0.25f * clamped));
        SDL_SetTextureColorMod(m_stickGlow, color.r, color.g, color.b);
        SDL_SetTextureAlphaMod(m_stickGlow, static_cast<Uint8>(245.0f * clamped));
        SDL_Rect outerDst = {cx - haloRadius, cy - haloRadius, haloRadius * 2, haloRadius * 2};
        SDL_RenderCopy(m_renderer, m_stickGlow, nullptr, &outerDst);

        int innerRadius = static_cast<int>(baseRadius * 1.15f);
        SDL_SetTextureAlphaMod(m_stickGlow, static_cast<Uint8>(175.0f * clamped));
        SDL_Rect innerDst = {cx - innerRadius, cy - innerRadius, innerRadius * 2, innerRadius * 2};
        SDL_RenderCopy(m_renderer, m_stickGlow, nullptr, &innerDst);
    }

    void drawBoxGlow(int x, int y, int w, int h, float intensity, SDL_Color color, SDL_Texture* customShapeTex = nullptr) const {
        if (intensity <= 0.01f) return;
        float clamped = std::clamp(intensity, 0.0f, 1.0f);

        if (customShapeTex) {
            SDL_SetTextureColorMod(customShapeTex, color.r, color.g, color.b);
            SDL_SetTextureAlphaMod(customShapeTex, static_cast<Uint8>(255.0f * clamped));
            SDL_Rect dst = {x - 20, y - 20, w + 40, h + 40};
            SDL_RenderCopy(m_renderer, customShapeTex, nullptr, &dst);
            return;
        }

        if (!m_boxGlow) return;
        int padX = m_customBox ? 22 : std::max(14, w / 9);
        int padY = m_customBox ? 20 : std::max(12, h / 3);
        Uint8 alpha = m_customBox
            ? static_cast<Uint8>(255.0f * clamped)
            : static_cast<Uint8>(245.0f * clamped);

        SDL_SetTextureColorMod(m_boxGlow, color.r, color.g, color.b);
        SDL_SetTextureAlphaMod(m_boxGlow, alpha);
        SDL_Rect dst = {x - padX, y - padY, w + padX * 2, h + padY * 2};
        SDL_RenderCopy(m_renderer, m_boxGlow, nullptr, &dst);
    }

    bool hasCustomCircle() const { return m_customCircle; }
    bool hasCustomBox() const { return m_customBox; }

    void clear() {
        if (m_circleGlow) { SDL_DestroyTexture(m_circleGlow); m_circleGlow = nullptr; }
        if (m_stickGlow)  { SDL_DestroyTexture(m_stickGlow);  m_stickGlow = nullptr; }
        if (m_boxGlow)    { SDL_DestroyTexture(m_boxGlow);    m_boxGlow = nullptr; }
    }

    ~GlowCache() {
        clear();
    }

private:
    static SDL_Texture* createRadialGlowTexture(SDL_Renderer* renderer, int size, float peakAlpha, float falloffPow) {
        SDL_Surface* surf = SDL_CreateRGBSurfaceWithFormat(0, size, size, 32, SDL_PIXELFORMAT_RGBA8888);
        if (!surf) return nullptr;

        SDL_LockSurface(surf);
        auto* pixels = static_cast<Uint32*>(surf->pixels);
        int pitchPixels = surf->pitch / 4;
        float half = size * 0.5f;
        float coreEnd = half * 0.42f;

        for (int y = 0; y < size; y++) {
            for (int x = 0; x < size; x++) {
                float dx = (x + 0.5f) - half;
                float dy = (y + 0.5f) - half;
                float dist = std::sqrt(dx * dx + dy * dy);
                float alpha = 0.0f;

                if (dist <= coreEnd) {
                    alpha = peakAlpha;
                } else if (dist < half) {
                    float t = (dist - coreEnd) / (half - coreEnd);
                    alpha = peakAlpha * std::pow(1.0f - t, falloffPow);
                }

                Uint8 a = static_cast<Uint8>(std::clamp(alpha, 0.0f, 1.0f) * 255.0f);
                pixels[y * pitchPixels + x] = SDL_MapRGBA(surf->format, 255, 255, 255, a);
            }
        }
        SDL_UnlockSurface(surf);

        SDL_Texture* tex = SDL_CreateTextureFromSurface(renderer, surf);
        SDL_FreeSurface(surf);
        if (tex) {
            SDL_SetTextureBlendMode(tex, SDL_BLENDMODE_ADD);
        }
        return tex;
    }

    static SDL_Texture* createBoxGlowTexture(SDL_Renderer* renderer, int w, int h, float peakAlpha, float falloffPow) {
        SDL_Surface* surf = SDL_CreateRGBSurfaceWithFormat(0, w, h, 32, SDL_PIXELFORMAT_RGBA8888);
        if (!surf) return nullptr;

        SDL_LockSurface(surf);
        auto* pixels = static_cast<Uint32*>(surf->pixels);
        int pitchPixels = surf->pitch / 4;

        float cx = w * 0.5f;
        float cy = h * 0.5f;
        float hx = cx - 32.0f;
        float hy = cy - 25.0f;
        float cornerR = 10.0f;
        float falloffSpan = 26.0f;

        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                float qx = std::fabs((x + 0.5f) - cx) - hx;
                float qy = std::fabs((y + 0.5f) - cy) - hy;
                float ox = std::max(qx, 0.0f);
                float oy = std::max(qy, 0.0f);
                float sdf = std::sqrt(ox * ox + oy * oy) + std::min(std::max(qx, qy), 0.0f) - cornerR;

                float alpha = 0.0f;
                if (sdf <= 0.0f) {
                    alpha = peakAlpha;
                } else if (sdf < falloffSpan) {
                    float t = sdf / falloffSpan;
                    alpha = peakAlpha * std::pow(1.0f - t, falloffPow);
                }

                Uint8 a = static_cast<Uint8>(std::clamp(alpha, 0.0f, 1.0f) * 255.0f);
                pixels[y * pitchPixels + x] = SDL_MapRGBA(surf->format, 255, 255, 255, a);
            }
        }
        SDL_UnlockSurface(surf);

        SDL_Texture* tex = SDL_CreateTextureFromSurface(renderer, surf);
        SDL_FreeSurface(surf);
        if (tex) {
            SDL_SetTextureBlendMode(tex, SDL_BLENDMODE_ADD);
        }
        return tex;
    }

    SDL_Renderer* m_renderer = nullptr;
    SDL_Texture* m_circleGlow = nullptr;
    SDL_Texture* m_stickGlow = nullptr;
    SDL_Texture* m_boxGlow = nullptr;
    bool m_customCircle = false;
    bool m_customStick = false;
    bool m_customBox = false;
};

void drawThickLine(SDL_Renderer* renderer, int x1, int y1, int x2, int y2, int thickness) {
    float dx = static_cast<float>(x2 - x1);
    float dy = static_cast<float>(y2 - y1);
    float len = std::sqrt(dx * dx + dy * dy);
    if (len < 0.001f) {
        SDL_RenderDrawPoint(renderer, x1, y1);
        return;
    }

    float nx = -dy / len;
    float ny = dx / len;
    int half = thickness / 2;

    for (int offset = -half; offset <= half; offset++) {
        int ox = static_cast<int>(std::round(nx * offset));
        int oy = static_cast<int>(std::round(ny * offset));
        SDL_RenderDrawLine(renderer, x1 + ox, y1 + oy, x2 + ox, y2 + oy);
    }
}

bool tryUnpackHorizonColor(u32 rgba, SDL_Color& outColor) {
    Uint8 r = static_cast<Uint8>(rgba & 0xFF);
    Uint8 g = static_cast<Uint8>((rgba >> 8) & 0xFF);
    Uint8 b = static_cast<Uint8>((rgba >> 16) & 0xFF);
    Uint8 a = static_cast<Uint8>((rgba >> 24) & 0xFF);
    if (a == 0) {
        return false;
    }
    outColor = SDL_Color{r, g, b, 255};
    return true;
}

SDL_Color scaleColor(SDL_Color c, float factor, Uint8 minVal = 0) {
    auto ch = [factor, minVal](Uint8 v) -> Uint8 {
        int scaled = static_cast<int>(v * factor);
        return static_cast<Uint8>(std::clamp(scaled, static_cast<int>(minVal), 255));
    };
    return SDL_Color{ch(c.r), ch(c.g), ch(c.b), c.a};
}

SDL_Color lerpColor(SDL_Color a, SDL_Color b, float t) {
    float c = std::clamp(t, 0.0f, 1.0f);
    return SDL_Color{
        static_cast<Uint8>(a.r + (b.r - a.r) * c),
        static_cast<Uint8>(a.g + (b.g - a.g) * c),
        static_cast<Uint8>(a.b + (b.b - a.b) * c),
        255
    };
}

SDL_Color makeJoyConGlowColor(SDL_Color mainCol) {
    float maxCh = std::max({1.0f, static_cast<float>(mainCol.r), static_cast<float>(mainCol.g), static_cast<float>(mainCol.b)});
    if (maxCh < 95.0f) {
        return {95, 200, 255, 255};
    }
    float boost = (maxCh < 155.0f) ? (155.0f / maxCh) : 1.0f;
    SDL_Color vibrant{
        static_cast<Uint8>(std::min(255.0f, mainCol.r * boost)),
        static_cast<Uint8>(std::min(255.0f, mainCol.g * boost)),
        static_cast<Uint8>(std::min(255.0f, mainCol.b * boost)),
        255
    };
    return lerpColor(vibrant, {255, 255, 255, 255}, 0.25f);
}

void drawJoyConShellFallback(SDL_Renderer* renderer, int x, int y, int w, int h, SDL_Color mainColor) {
    SDL_Color bodyFill = scaleColor(mainColor, 0.68f, 24);
    SDL_Rect body = {x, y, w, h};
    SDL_SetRenderDrawColor(renderer, bodyFill.r, bodyFill.g, bodyFill.b, 255);
    SDL_RenderFillRect(renderer, &body);
}

void drawModularButtonCircle(
    SDL_Renderer* renderer, const CircleCache& circles, const GlowCache& glow,
    SDL_Texture* btnTex,
    int cx, int cy, int r,
    float glowAmt, float pressAmt,
    SDL_Color idleFill, SDL_Color glowColor
) {
    int animR = std::max(8, r - static_cast<int>(std::round(2.2f * pressAmt)));
    int animCy = cy + static_cast<int>(std::round(1.2f * pressAmt));
    SDL_Color litSurface = lerpColor(idleFill, scaleColor(glowColor, 0.65f, 40), glowAmt * 0.55f);

    if (glowAmt > 0.01f) {
        glow.drawCircleGlow(cx, animCy, animR, glowAmt, glowColor);
    }

    if (btnTex) {
        SDL_SetTextureColorMod(btnTex, litSurface.r, litSurface.g, litSurface.b);
        SDL_Rect dst = {cx - animR, animCy - animR, animR * 2, animR * 2};
        SDL_RenderCopy(renderer, btnTex, nullptr, &dst);
    } else {
        circles.drawFilled(cx, animCy, animR, litSurface);
    }

    if (glowAmt > 0.01f && !glow.hasCustomCircle()) {
        glow.drawCircleGlow(cx, animCy, static_cast<int>(animR * 0.72f), glowAmt * 0.72f, glowColor);
    }
}

void drawModularButtonRect(
    SDL_Renderer* renderer, TextRenderer& text, const GlowCache& glow,
    SDL_Texture* baseTex, SDL_Texture* glyphTex, SDL_Texture* customGlowTex,
    const char* fallbackLabel,
    int x, int y, int w, int h,
    float glowAmt, float pressAmt,
    SDL_Color idleFill, SDL_Color glowColor,
    bool emitGlow = true
) {
    int pressY = static_cast<int>(std::round(1.5f * pressAmt));
    int insetX = static_cast<int>(std::round(1.0f * pressAmt));
    int ax = x + insetX;
    int ay = y + pressY;
    int aw = std::max(4, w - insetX * 2);
    int ah = std::max(4, h - (pressY > 0 ? 1 : 0));

    SDL_Color litSurface = lerpColor(idleFill, scaleColor(glowColor, 0.65f, 40), glowAmt * 0.55f);
    SDL_Rect rect = {ax, ay, aw, ah};

    if (emitGlow && glowAmt > 0.01f) {
        glow.drawBoxGlow(ax, ay, aw, ah, glowAmt, glowColor, customGlowTex);
    }

    if (baseTex) {
        SDL_SetTextureColorMod(baseTex, litSurface.r, litSurface.g, litSurface.b);
        SDL_RenderCopy(renderer, baseTex, nullptr, &rect);
    } else {
        SDL_SetRenderDrawColor(renderer, litSurface.r, litSurface.g, litSurface.b, 255);
        SDL_RenderFillRect(renderer, &rect);

        if (fallbackLabel && fallbackLabel[0] != '\0') {
            text.drawCentered(false, fallbackLabel, ax + aw / 2, ay + (ah / 2) - 8, {248, 250, 255, 255});
        }
    }

    if (emitGlow && glowAmt > 0.01f && !customGlowTex && !glow.hasCustomBox()) {
        glow.drawBoxGlow(ax + 2, ay + 2, std::max(4, aw - 4), std::max(4, ah - 4), glowAmt * 0.70f, glowColor);
    }

    if (glyphTex) {
        SDL_RenderCopy(renderer, glyphTex, nullptr, &rect);
    }
}

void drawRailStrip(
    SDL_Renderer* renderer, TextRenderer& text, const GlowCache& glow,
    SDL_Texture* railBaseTex, SDL_Texture* railGlyphTex, SDL_Texture* customRailGlowTex,
    int x, int y,
    const char* topLabel, const char* botLabel,
    float topGlow, float botGlow,
    float topPress, float botPress,
    SDL_Color accentColor, SDL_Color glowColor
) {
    SDL_Color alwaysWhite = {248, 250, 255, 255};
    constexpr int stripW = 42;
    constexpr int stripH = 240;

    if (topGlow > 0.01f) {
        glow.drawBoxGlow(x + 4, y + 14, 34, 92, topGlow, glowColor, customRailGlowTex);
    }
    if (botGlow > 0.01f) {
        glow.drawBoxGlow(x + 4, y + 134, 34, 92, botGlow, glowColor, customRailGlowTex);
    }

    if (railBaseTex) {
        SDL_Rect stripRect = {x, y, stripW, stripH};
        SDL_SetTextureColorMod(railBaseTex, accentColor.r, accentColor.g, accentColor.b);
        SDL_RenderCopy(renderer, railBaseTex, nullptr, &stripRect);

        if (!customRailGlowTex && !glow.hasCustomBox()) {
            if (topGlow > 0.01f) {
                glow.drawBoxGlow(x + 6, y + 18, 30, 84, topGlow * 0.70f, glowColor);
            }
            if (botGlow > 0.01f) {
                glow.drawBoxGlow(x + 6, y + 138, 30, 84, botGlow * 0.70f, glowColor);
            }
        }

        if (railGlyphTex) {
            SDL_RenderCopy(renderer, railGlyphTex, nullptr, &stripRect);
        }
        return;
    }

    auto drawSingleRail = [&](int ry, const char* lbl, float gAmt, float pAmt) {
        int inset = static_cast<int>(std::round(1.5f * pAmt));
        SDL_Rect rect = {x + 2 + inset, ry + inset, 38 - inset * 2, 96 - inset * 2};
        SDL_Color base = {30, 34, 45, 255};
        SDL_Color fill = lerpColor(base, scaleColor(glowColor, 0.65f, 40), gAmt * 0.55f);

        SDL_SetRenderDrawColor(renderer, fill.r, fill.g, fill.b, 255);
        SDL_RenderFillRect(renderer, &rect);

        text.drawCentered(true, lbl, x + 21, ry + 41, alwaysWhite);
    };

    drawSingleRail(y + 8, topLabel, topGlow, topPress);
    drawSingleRail(y + 136, botLabel, botGlow, botPress);
}

void drawStickVisualizer(
    SDL_Renderer* renderer, TextRenderer& text, const CircleCache& circles, const GlowCache& glow,
    SDL_Texture* stickCapTex,
    int cx, int cy, int radius,
    float nx, float ny, float clickGlow, float clickPress, bool insideJoyCon,
    SDL_Color accentColor, SDL_Color glowColor,
    const char* coordXStr, const char* coordYStr,
    const char* circStr, const char* driftStr, SDL_Color driftCol,
    const StickMetrics* metrics,
    const StickDriftTracker* drift,
    const StickTravelTracker* travel,
    const StickTrailTracker* trail
) {
    bool drifting = (drift != nullptr) && drift->isDriftingNow();

    circles.drawFilled(cx, cy, radius, {24, 27, 36, 255});

    SDL_Color ringCol = scaleColor(accentColor, 0.85f, 95);

    if (!insideJoyCon) {
        circles.drawOutline(cx, cy, radius, ringCol);
        circles.drawOutline(cx, cy, static_cast<int>(radius * 0.15f), {70, 76, 92, 255});
    }

    SDL_SetRenderDrawColor(renderer, 58, 64, 78, 255);
    SDL_RenderDrawLine(renderer, cx - radius + 6, cy, cx + radius - 6, cy);
    SDL_RenderDrawLine(renderer, cx, cy - radius + 6, cx, cy + radius - 6);

    if (metrics && metrics->activeSectors > 1) {
        SDL_Color traceColor = (metrics->avgCircularityError > 12.0f)
            ? SDL_Color{255, 185, 55, 255}
            : SDL_Color{40, 245, 175, 255};

        SDL_SetRenderDrawColor(renderer, traceColor.r, traceColor.g, traceColor.b, 255);
        for (int i = 0; i < SECTORS; i++) {
            if (metrics->maxRadius[i] <= 0.0f) continue;

            float a1 = (2.0f * PI * i) / SECTORS;
            int x1 = cx + static_cast<int>(std::cos(a1) * std::min(metrics->maxRadius[i], 1.15f) * radius);
            int y1 = cy + static_cast<int>(std::sin(a1) * std::min(metrics->maxRadius[i], 1.15f) * radius);
            circles.drawFilled(x1, y1, 2, traceColor);

            int next = (i + 1) % SECTORS;
            if (metrics->maxRadius[next] > 0.0f) {
                float a2 = (2.0f * PI * next) / SECTORS;
                int x2 = cx + static_cast<int>(std::cos(a2) * std::min(metrics->maxRadius[next], 1.15f) * radius);
                int y2 = cy + static_cast<int>(std::sin(a2) * std::min(metrics->maxRadius[next], 1.15f) * radius);
                drawThickLine(renderer, x1, y1, x2, y2, 3);
            }
        }
    }

    if (trail != nullptr && trail->count() > 1) {
        size_t n = trail->count();
        SDL_Color trailCol = scaleColor(glowColor, 1.0f, 110);
        for (size_t i = 0; i + 1 < n; i++) {
            auto pt = trail->getOrdered(i);
            float t = static_cast<float>(i + 1) / static_cast<float>(n);
            int tx = cx + static_cast<int>(pt.nx * (radius - 8));
            int ty = cy + static_cast<int>(pt.ny * (radius - 8));
            int tr = insideJoyCon ? static_cast<int>(3 + 4 * t) : static_cast<int>(2 + 4 * t);
            Uint8 ta = static_cast<Uint8>((insideJoyCon ? 75.0f : 120.0f) * t * t);
            if (ta > 6) {
                circles.drawFilled(tx, ty, tr, SDL_Color{trailCol.r, trailCol.g, trailCol.b, ta});
            }
        }
    }

    int dotX = cx + static_cast<int>(nx * (radius - 8));
    int dotY = cy + static_cast<int>(ny * (radius - 8));

    SDL_Color dotColor = {0, 210, 255, 255};
    if (clickGlow > 0.25f) dotColor = glowColor;
    else if (drifting) dotColor = {255, 180, 50, 255};

    if (stickCapTex && insideJoyCon) {
        int capSize = std::max(44, static_cast<int>(std::round(radius * 1.17f)) - static_cast<int>(std::round(4.0f * clickPress)));
        if (clickGlow > 0.01f) {
            glow.drawStickGlow(dotX, dotY, capSize / 2, clickGlow, glowColor);
        } else if (drifting) {
            glow.drawStickGlow(dotX, dotY, capSize / 2, 0.55f, {255, 180, 50, 255});
        }
        SDL_Rect capDst = {dotX - capSize / 2, dotY - capSize / 2, capSize, capSize};
        SDL_RenderCopy(renderer, stickCapTex, nullptr, &capDst);
    } else {
        if (clickGlow > 0.01f) {
            if (insideJoyCon) {
                glow.drawStickGlow(dotX, dotY, 14, clickGlow, glowColor);
            } else {
                glow.drawCircleGlow(dotX, dotY, 11, clickGlow, glowColor);
            }
        }
        SDL_SetRenderDrawColor(renderer, 110, 220, 255, 255);
        drawThickLine(renderer, cx, cy, dotX, dotY, 2);
        int dotR = std::max(5, 8 - static_cast<int>(std::round(1.5f * clickPress)));
        circles.drawFilled(dotX, dotY, dotR, dotColor);
    }

    SDL_Color textWhite = {235, 240, 248, 255};
    SDL_Color muted = {150, 160, 180, 255};

    if (insideJoyCon) {
        if (coordXStr && coordYStr) {
            text.drawCentered(false, coordXStr, cx, cy + radius + 8, textWhite);
            text.drawCentered(false, coordYStr, cx, cy + radius + 26, textWhite);
        }
        return;
    }

    int curY = cy + radius + 8;

    if (metrics && circStr) {
        SDL_Color errColor = (metrics->avgCircularityError > 12.0f)
            ? SDL_Color{255, 180, 60, 255}
            : SDL_Color{90, 235, 150, 255};
        text.drawCentered(false, circStr, cx, curY, errColor);
        curY += 18;
    }

    if (drift && driftStr) {
        text.drawCentered(true, driftStr, cx, curY, driftCol);
        curY += 16;
    }

    if (travel) {
        char lineReturn[48];
        if (travel->sampleCount() > 0) {
            std::snprintf(lineReturn, sizeof(lineReturn), "Return: %.0fms (Avg %.0fms)",
                          travel->lastReturnMs(), travel->avgReturnMs());
        } else {
            std::snprintf(lineReturn, sizeof(lineReturn), "Return: --ms (Avg --ms)");
        }
        text.drawCentered(true, lineReturn, cx, curY, textWhite);
        curY += 18;

        char badgeText[48];
        SDL_Color badgeTextCol = muted;
        SDL_Color badgeBorderCol = {60, 68, 85, 255};

        if (travel->isStalledNow() || travel->stallCount() > 0) {
            std::snprintf(badgeText, sizeof(badgeText), "STALLED! (Stuck)");
            badgeTextCol = {255, 95, 95, 255};
            badgeBorderCol = {200, 70, 70, 255};
        } else if (travel->sampleCount() >= 2 && travel->spreadMs() >= 45.0f) {
            std::snprintf(badgeText, sizeof(badgeText), "INCONSISTENT (%.0fms)", travel->spreadMs());
            badgeTextCol = {255, 180, 60, 255};
            badgeBorderCol = {205, 140, 45, 255};
        } else if (travel->sampleCount() >= 1 && travel->avgReturnMs() >= 85.0f) {
            std::snprintf(badgeText, sizeof(badgeText), "SLOW RETURN (%.0fms)", travel->avgReturnMs());
            badgeTextCol = {255, 180, 60, 255};
            badgeBorderCol = {205, 140, 45, 255};
        } else if (travel->sampleCount() >= 3) {
            std::snprintf(badgeText, sizeof(badgeText), "STABLE (Spread %.0fms)", travel->spreadMs());
            badgeTextCol = {90, 235, 150, 255};
            badgeBorderCol = {60, 175, 110, 255};
        } else if (travel->sampleCount() > 0) {
            std::snprintf(badgeText, sizeof(badgeText), "TEST AGAIN (%d/3)", travel->sampleCount());
            badgeTextCol = {110, 220, 255, 255};
            badgeBorderCol = {70, 155, 190, 255};
        } else {
            std::snprintf(badgeText, sizeof(badgeText), "FLICK & RELEASE");
        }

        float pulse = travel->badgePulse();
        SDL_Color bgCol = lerpColor({18, 21, 29, 255}, scaleColor(badgeBorderCol, 0.45f, 20), pulse * 0.65f);
        SDL_Color brCol = lerpColor(badgeBorderCol, {255, 255, 255, 255}, pulse * 0.55f);

        SDL_Rect badge = {cx - 102, curY, 204, 22};
        SDL_SetRenderDrawColor(renderer, bgCol.r, bgCol.g, bgCol.b, 255);
        SDL_RenderFillRect(renderer, &badge);
        SDL_SetRenderDrawColor(renderer, brCol.r, brCol.g, brCol.b, 255);
        SDL_RenderDrawRect(renderer, &badge);
        text.drawCentered(true, badgeText, cx, curY + 5, badgeTextCol);
    }
}

void drawBatteryIndicator(
    SDL_Renderer* renderer, TextRenderer& text,
    int x, int y, const char* label,
    bool valid, const HidPowerInfo& info, SDL_Color accentCol
) {
    SDL_Color white = {235, 240, 248, 255};
    SDL_Color muted = {145, 155, 175, 255};

    text.drawLeft(true, label, x, y + 2, scaleColor(accentCol, 1.0f, 115));

    int iconX = x + 32;
    int iconY = y + 2;
    int iconW = 28;
    int iconH = 14;

    SDL_Rect body = {iconX, iconY, iconW, iconH};
    SDL_Rect tip  = {iconX + iconW, iconY + 4, 3, 6};
    SDL_SetRenderDrawColor(renderer, 20, 23, 31, 255);
    SDL_RenderFillRect(renderer, &body);
    SDL_SetRenderDrawColor(renderer, 110, 120, 140, 255);
    SDL_RenderDrawRect(renderer, &body);
    SDL_RenderFillRect(renderer, &tip);

    char statStr[32];
    if (!valid) {
        std::snprintf(statStr, sizeof(statStr), "--%%");
        text.drawLeft(true, statStr, iconX + iconW + 8, y + 2, muted);
        return;
    }

    int lvl = std::clamp<int>(info.battery_level, 0, 4);
    bool charging = info.is_charging;
    int pct = lvl * 25;

    SDL_Color fillCol = {80, 235, 145, 255};
    if (charging) {
        fillCol = {70, 210, 255, 255};
    } else if (lvl <= 1) {
        fillCol = {255, 85, 95, 255};
    } else if (lvl == 2) {
        fillCol = {255, 185, 60, 255};
    }

    int innerMaxW = iconW - 4;
    int fillW = (lvl * innerMaxW) / 4;
    if (fillW > 0) {
        SDL_Rect fillRect = {iconX + 2, iconY + 2, fillW, iconH - 4};
        SDL_SetRenderDrawColor(renderer, fillCol.r, fillCol.g, fillCol.b, 255);
        SDL_RenderFillRect(renderer, &fillRect);
    }

    if (charging) {
        std::snprintf(statStr, sizeof(statStr), "%d%% (CHG)", pct);
        text.drawLeft(true, statStr, iconX + iconW + 8, y + 2, fillCol);
    } else {
        std::snprintf(statStr, sizeof(statStr), "%d%%", pct);
        text.drawLeft(true, statStr, iconX + iconW + 8, y + 2, white);
    }
}

void drawInputHistoryPanel(
    SDL_Renderer* renderer, TextRenderer& text,
    int x, int y, int w,
    const InputHistoryTracker& history
) {
    SDL_Color white = {235, 240, 248, 255};
    SDL_Color muted = {145, 155, 175, 255};
    SDL_Color green = {80, 235, 145, 255};
    SDL_Color coral = {255, 85, 95, 255};

    text.drawLeft(true, "RECENT INPUTS & CHATTERING", x, y, white);

    char statStr[48];
    if (history.chatterCount() > 0) {
        std::snprintf(statStr, sizeof(statStr), "CHATTER: %d (<40ms)", history.chatterCount());
        text.drawRight(true, statStr, x + w, y, coral);
    } else {
        std::snprintf(statStr, sizeof(statStr), "NO BOUNCE");
        text.drawRight(true, statStr, x + w, y, green);
    }

    int gap = 8;
    int pillW = (w - (static_cast<int>(InputHistoryTracker::MAX_ITEMS) - 1) * gap) / static_cast<int>(InputHistoryTracker::MAX_ITEMS);
    int pillH = 34;
    int py = y + 18;
    float slide = history.slideOffset();
    size_t itemCount = history.count();

    SDL_SetRenderDrawBlendMode(renderer, SDL_BLENDMODE_BLEND);

    for (size_t i = 0; i < InputHistoryTracker::MAX_ITEMS; i++) {
        int basePx = x + static_cast<int>(i) * (pillW + gap);

        if (i < itemCount) {
            const auto& ev = history.entry(i);
            int px = basePx;
            int offsetPy = py;
            Uint8 alpha = 255;

            if (i == 0 && slide > 0.005f) {
                float fade = 1.0f - slide;
                alpha = static_cast<Uint8>(std::clamp(fade * 255.0f, 0.0f, 255.0f));
                offsetPy = py + static_cast<int>(std::round(slide * 4.0f));
            } else if (i > 0 && slide > 0.005f) {
                px = basePx - static_cast<int>(std::round(slide * static_cast<float>(pillW + gap)));
            }

            SDL_Rect pill = {px, offsetPy, pillW, pillH};
            SDL_Color bg = ev.chatter ? SDL_Color{62, 24, 30, alpha} : SDL_Color{28, 32, 43, alpha};
            SDL_Color br = ev.chatter ? SDL_Color{coral.r, coral.g, coral.b, alpha} : SDL_Color{68, 76, 95, alpha};

            SDL_SetRenderDrawColor(renderer, bg.r, bg.g, bg.b, alpha);
            SDL_RenderFillRect(renderer, &pill);
            SDL_SetRenderDrawColor(renderer, br.r, br.g, br.b, alpha);
            SDL_RenderDrawRect(renderer, &pill);

            text.drawCentered(true, ev.label, px + pillW / 2, offsetPy + 4, ev.chatter ? coral : white, alpha);

            char sub[20];
            if (ev.gapMs > 0.0f && ev.gapMs < 1000.0f) {
                std::snprintf(sub, sizeof(sub), "%.0fms", ev.gapMs);
            } else {
                std::snprintf(sub, sizeof(sub), "OK");
            }
            text.drawCentered(true, sub, px + pillW / 2, offsetPy + 18, ev.chatter ? coral : muted, alpha);
        } else {
            SDL_Rect pill = {basePx, py, pillW, pillH};
            SDL_SetRenderDrawColor(renderer, 19, 22, 30, 255);
            SDL_RenderFillRect(renderer, &pill);
            SDL_SetRenderDrawColor(renderer, 42, 47, 60, 255);
            SDL_RenderDrawRect(renderer, &pill);
            text.drawCentered(true, "---", basePx + pillW / 2, py + 11, {80, 88, 105, 255});
        }
    }

    SDL_SetRenderDrawBlendMode(renderer, SDL_BLENDMODE_NONE);
}

void drawVerticalColorBadge(SDL_Renderer* renderer, TextRenderer& text, int x, int y, bool isLeftSide, SDL_Color color) {
    const int w = 28;
    const int h = 132;
    SDL_Rect pill = {x, y, w, h};
    SDL_SetRenderDrawColor(renderer, 20, 23, 31, 240);
    SDL_RenderFillRect(renderer, &pill);

    SDL_Color border = scaleColor(color, 1.0f, 70);
    SDL_SetRenderDrawColor(renderer, border.r, border.g, border.b, 255);
    SDL_RenderDrawRect(renderer, &pill);

    char hexStr[16];
    std::snprintf(hexStr, sizeof(hexStr), "#%02X%02X%02X", color.r, color.g, color.b);

    int cx = x + (w / 2);
    if (isLeftSide) {
        SDL_Rect swatch = {cx - 6, y + h - 22, 12, 12};
        SDL_SetRenderDrawColor(renderer, color.r, color.g, color.b, 255);
        SDL_RenderFillRect(renderer, &swatch);
        SDL_SetRenderDrawColor(renderer, 220, 225, 235, 255);
        SDL_RenderDrawRect(renderer, &swatch);

        text.drawVertical(true, hexStr, cx, y + 54, -90.0, {225, 230, 240, 255});
    } else {
        SDL_Rect swatch = {cx - 6, y + 10, 12, 12};
        SDL_SetRenderDrawColor(renderer, color.r, color.g, color.b, 255);
        SDL_RenderFillRect(renderer, &swatch);
        SDL_SetRenderDrawColor(renderer, 220, 225, 235, 255);
        SDL_RenderDrawRect(renderer, &swatch);

        text.drawVertical(true, hexStr, cx, y + 78, 90.0, {225, 230, 240, 255});
    }
}

void drawGyroBox(
    SDL_Renderer* renderer, TextRenderer& text, const CircleCache& circles,
    int cx, int boxY, int boxW, int boxH,
    const char* subLabel, const char* gyroStr, const char* accelStr,
    SDL_Color accentColor, const HidSixAxisSensorState& state
) {
    SDL_Color white = {225, 230, 240, 255};
    SDL_Color muted = {150, 160, 180, 255};
    SDL_Color lineCol = scaleColor(accentColor, 1.0f, 95);

    int boxX = cx - boxW / 2;
    int midY = boxY + boxH / 2;

    SDL_Rect box = {boxX, boxY, boxW, boxH};
    SDL_SetRenderDrawColor(renderer, 28, 31, 40, 255);
    SDL_RenderFillRect(renderer, &box);
    SDL_SetRenderDrawColor(renderer, 70, 76, 92, 255);
    SDL_RenderDrawRect(renderer, &box);

    SDL_SetRenderDrawColor(renderer, 55, 62, 78, 255);
    SDL_RenderDrawLine(renderer, boxX + 5, midY, boxX + boxW - 5, midY);
    SDL_RenderDrawLine(renderer, cx, boxY + 5, cx, boxY + boxH - 5);

    float roll = std::clamp(state.acceleration.x, -1.0f, 1.0f);
    float pitch = std::clamp(state.acceleration.y, -1.0f, 1.0f);
    int yLeft = std::clamp(midY + static_cast<int>((pitch - roll * 0.7f) * 20.0f), boxY + 4, boxY + boxH - 4);
    int yRight = std::clamp(midY + static_cast<int>((pitch + roll * 0.7f) * 20.0f), boxY + 4, boxY + boxH - 4);

    SDL_SetRenderDrawColor(renderer, lineCol.r, lineCol.g, lineCol.b, 255);
    drawThickLine(renderer, boxX + 6, yLeft, boxX + boxW - 6, yRight, 2);

    int maxDX = (boxW / 2) - 8;
    int maxDY = (boxH / 2) - 8;
    int gx = cx + static_cast<int>(std::clamp(state.angular_velocity.z, -1.5f, 1.5f) / 1.5f * maxDX);
    int gy = midY + static_cast<int>(std::clamp(state.angular_velocity.x, -1.5f, 1.5f) / 1.5f * maxDY);
    circles.drawFilled(gx, gy, 4, {255, 195, 70, 255});

    int textY = boxY + boxH + 6;
    if (subLabel != nullptr) {
        text.drawCentered(true, subLabel, cx, textY, lineCol);
        textY += 15;
    }

    if (gyroStr)  text.drawCentered(true, gyroStr, cx, textY, white);
    if (accelStr) text.drawCentered(true, accelStr, cx, textY + 15, muted);
}

void drawRumblePanel(
    SDL_Renderer* renderer, TextRenderer& text,
    int cx, int topY, int rumbleMode,
    float ampL, float ampR, const char* sweepSubStr,
    SDL_Color leftColor, SDL_Color rightColor
) {
    SDL_Color coral = {255, 69, 84, 255};
    SDL_Color white = {225, 230, 240, 255};
    SDL_Color muted = {150, 160, 180, 255};
    SDL_Color green = {80, 240, 145, 255};

    text.drawCentered(false, "HD RUMBLE", cx, topY, coral);

    int barW = 48;
    int barH = 52;
    int barY = topY + 22;
    int leftX = cx - barW - 10;
    int rightX = cx + 10;

    SDL_Rect bgL = {leftX, barY, barW, barH};
    SDL_SetRenderDrawColor(renderer, 28, 31, 40, 255);
    SDL_RenderFillRect(renderer, &bgL);
    if (ampL > 0.01f) {
        int fillH = static_cast<int>(barH * std::clamp(ampL, 0.0f, 1.0f));
        SDL_Rect fillL = {leftX, barY + (barH - fillH), barW, fillH};
        SDL_Color fillColL = scaleColor(leftColor, 1.0f, 95);
        SDL_SetRenderDrawColor(renderer, fillColL.r, fillColL.g, fillColL.b, 255);
        SDL_RenderFillRect(renderer, &fillL);
    }
    SDL_SetRenderDrawColor(renderer, 80, 88, 105, 255);
    SDL_RenderDrawRect(renderer, &bgL);
    text.drawCentered(false, "L", leftX + barW / 2, barY + 17, white);

    SDL_Rect bgR = {rightX, barY, barW, barH};
    SDL_SetRenderDrawColor(renderer, 28, 31, 40, 255);
    SDL_RenderFillRect(renderer, &bgR);
    if (ampR > 0.01f) {
        int fillH = static_cast<int>(barH * std::clamp(ampR, 0.0f, 1.0f));
        SDL_Rect fillR = {rightX, barY + (barH - fillH), barW, fillH};
        SDL_Color fillColR = scaleColor(rightColor, 1.0f, 95);
        SDL_SetRenderDrawColor(renderer, fillColR.r, fillColR.g, fillColR.b, 255);
        SDL_RenderFillRect(renderer, &fillR);
    }
    SDL_SetRenderDrawColor(renderer, 80, 88, 105, 255);
    SDL_RenderDrawRect(renderer, &bgR);
    text.drawCentered(false, "R", rightX + barW / 2, barY + 17, white);

    const char* modeNames[] = {
        "Mode: OFF",
        "Manual (ZL / ZR)",
        "Auto: Left (160Hz)",
        "Auto: Right (320Hz)",
        "Auto: Dual Sweep"
    };

    bool active = (ampL > 0.01f || ampR > 0.01f);
    SDL_Color modeColor = (rumbleMode == 0) ? muted : (active ? green : white);
    text.drawCentered(true, modeNames[rumbleMode], cx, barY + barH + 10, modeColor);

    const char* subPtr = "Auto Vibration";
    if (rumbleMode == 0) {
        subPtr = "Hold [+] 0.8s";
    } else if (rumbleMode == 1) {
        subPtr = "Hold ZL / ZR";
    } else if (rumbleMode == 4 && sweepSubStr != nullptr) {
        subPtr = sweepSubStr;
    }
    text.drawCentered(true, subPtr, cx, barY + barH + 26, muted);
}

// Hardware-accelerated alpha backdrop + slide-up card animation (no CPU blur)
void drawGuideModal(SDL_Renderer* renderer, TextRenderer& text, float animProgress) {
    float p = std::clamp(animProgress, 0.0f, 1.0f);
    if (p <= 0.005f) return;

    float eased = easeOutCubic(p);
    Uint8 uiAlpha = static_cast<Uint8>(std::round(255.0f * p));
    Uint8 backdropAlpha = static_cast<Uint8>(std::round(215.0f * p));
    int slideY = static_cast<int>(std::round((1.0f - eased) * 18.0f));

    SDL_SetRenderDrawBlendMode(renderer, SDL_BLENDMODE_BLEND);

    SDL_Rect fullScreen = {0, 0, 1280, 720};
    SDL_SetRenderDrawColor(renderer, 8, 10, 16, backdropAlpha);
    SDL_RenderFillRect(renderer, &fullScreen);

    int baseY = 56 + slideY;
    SDL_Rect card = {190, baseY, 900, 608};
    SDL_SetRenderDrawColor(renderer, 22, 25, 34, uiAlpha);
    SDL_RenderFillRect(renderer, &card);
    SDL_SetRenderDrawColor(renderer, 85, 96, 122, uiAlpha);
    SDL_RenderDrawRect(renderer, &card);

    SDL_Rect header = {190, baseY, 900, 48};
    SDL_SetRenderDrawColor(renderer, 30, 35, 48, uiAlpha);
    SDL_RenderFillRect(renderer, &header);
    SDL_SetRenderDrawColor(renderer, 75, 86, 110, uiAlpha);
    SDL_RenderDrawLine(renderer, 190, baseY + 48, 1090, baseY + 48);

    SDL_Color white  = {240, 244, 252, 255};
    SDL_Color body   = {200, 208, 224, 255};
    SDL_Color muted  = {145, 155, 175, 255};
    SDL_Color cyan   = {70, 215, 245, 255};
    SDL_Color coral  = {255, 95, 108, 255};
    SDL_Color amber  = {255, 190, 65, 255};
    SDL_Color green  = {80, 235, 145, 255};

    text.drawLeft(false, "JOYCON TESTER 3000 — USER & DIAGNOSTIC GUIDE", 214, baseY + 15, white, uiAlpha);

    SDL_Rect closeBtn = {972, baseY + 10, 98, 28};
    SDL_SetRenderDrawColor(renderer, 195, 58, 70, uiAlpha);
    SDL_RenderFillRect(renderer, &closeBtn);
    SDL_SetRenderDrawColor(renderer, 245, 130, 140, uiAlpha);
    SDL_RenderDrawRect(renderer, &closeBtn);
    text.drawCentered(true, "CLOSE [B]", 1021, baseY + 18, white, uiAlpha);

    SDL_SetRenderDrawColor(renderer, 55, 62, 78, uiAlpha);
    SDL_RenderDrawLine(renderer, 635, baseY + 62, 635, baseY + 554);

    int lx = 214;
    text.drawLeft(false, "1. BUTTONS, CHATTERING & BATTERY", lx, baseY + 62, cyan, uiAlpha);
    text.drawLeft(true, "- Recent Inputs logs presses and flags switch bounce", lx, baseY + 84, body, uiAlpha);
    text.drawLeft(true, "  (double-triggers < 40ms) as CHATTER in red.", lx, baseY + 100, body, uiAlpha);
    text.drawLeft(true, "- Top bar reads SPI shell colors, battery level %,", lx, baseY + 116, body, uiAlpha);
    text.drawLeft(true, "  charging status, and live HID polling rate (Hz).", lx, baseY + 132, body, uiAlpha);

    text.drawLeft(false, "2. HD RUMBLE & NFC / AMIIBO READER", lx, baseY + 164, coral, uiAlpha);
    text.drawLeft(true, "- Hold [+] (0.8s) to cycle 5 vibration test modes:", lx, baseY + 186, body, uiAlpha);
    text.drawLeft(true, "  OFF -> Manual (ZL/ZR) -> Left -> Right -> Dual Sweep.", lx, baseY + 202, body, uiAlpha);
    text.drawLeft(true, "- Tap [NFC] box or Hold [L3+R3] (0.8s) to scan Amiibo", lx, baseY + 218, body, uiAlpha);
    text.drawLeft(true, "  tags on Joy-Con (R) or Pro Controller.", lx, baseY + 234, body, uiAlpha);

    text.drawLeft(false, "3. TOUCHSCREEN & 6-AXIS MOTION", lx, baseY + 266, amber, uiAlpha);
    text.drawLeft(true, "- Touch anywhere on screen to test digitizer accuracy.", lx, baseY + 288, body, uiAlpha);
    text.drawLeft(true, "- Gyro/Accel box displays tilt horizon (Accel) and", lx, baseY + 304, body, uiAlpha);
    text.drawLeft(true, "  angular velocity dot (Gyro).", lx, baseY + 320, body, uiAlpha);

    text.drawLeft(false, "4. HOLD SHORTCUTS (ANTI-ACCIDENTAL)", lx, baseY + 352, green, uiAlpha);
    text.drawLeft(true, "Hold [-] (0.8s)          Reset Stick & Chatter stats", lx, baseY + 374, white, uiAlpha);
    text.drawLeft(true, "Hold [+] (0.8s)          Switch HD Rumble test mode", lx, baseY + 391, white, uiAlpha);
    text.drawLeft(true, "Hold [L3+R3] (0.8s)      Toggle NFC / Amiibo Scan", lx, baseY + 408, white, uiAlpha);
    text.drawLeft(true, "Hold [L+R] (0.8s)        Toggle Guide (or [SL+SR])", lx, baseY + 425, white, uiAlpha);
    text.drawLeft(true, "Hold [+ & -] (1.2s)      Exit to Homebrew Menu", lx, baseY + 442, white, uiAlpha);
    text.drawLeft(true, "Hold [SL+SR+Stick] 1.2s  Exit (Single Joy-Con mode)", lx, baseY + 459, white, uiAlpha);

    int rx = 656;
    text.drawLeft(false, "5. CIRCULARITY & RESTING DRIFT", rx, baseY + 62, green, uiAlpha);
    text.drawLeft(true, "- Rotate each stick 360 deg along the outer rim to", rx, baseY + 84, body, uiAlpha);
    text.drawLeft(true, "  measure outer gate circularity error (<12% = Good).", rx, baseY + 100, body, uiAlpha);
    text.drawLeft(true, "- Release sticks completely (0.85s motionless) to", rx, baseY + 116, body, uiAlpha);
    text.drawLeft(true, "  detect true resting drift or phantom jitter.", rx, baseY + 132, body, uiAlpha);

    text.drawLeft(false, "6. SNAP-BACK RETURN TIME (Return & Avg)", rx, baseY + 164, cyan, uiAlpha);
    text.drawLeft(true, "- Flick the stick to the edge and release naturally.", rx, baseY + 186, body, uiAlpha);
    text.drawLeft(true, "- Tracks hardware travel time (ms) from edge (88%)", rx, baseY + 202, body, uiAlpha);
    text.drawLeft(true, "  back to center deadzone (12%).", rx, baseY + 218, body, uiAlpha);
    text.drawLeft(true, "- Healthy springs snap back to center in under 85ms.", rx, baseY + 234, body, uiAlpha);

    text.drawLeft(false, "7. INTERMITTENT DRIFT & STALL STATUS", rx, baseY + 266, amber, uiAlpha);
    text.drawLeft(true, "- Repeat 3+ flicks across directions to check Spread", rx, baseY + 288, body, uiAlpha);
    text.drawLeft(true, "  (time difference between fastest & slowest return):", rx, baseY + 304, body, uiAlpha);
    text.drawLeft(true, "* STABLE: Fast & consistent centering (Spread < 45ms).", rx, baseY + 325, green, uiAlpha);
    text.drawLeft(true, "* INCONSISTENT: Erratic spring (Spread >= 45ms).", rx, baseY + 343, amber, uiAlpha);
    text.drawLeft(true, "* SLOW RETURN: Sluggish centering (Avg >= 85ms).", rx, baseY + 361, amber, uiAlpha);
    text.drawLeft(true, "* STALLED!: Stick stuck outside center (> 500ms).", rx, baseY + 379, coral, uiAlpha);

    SDL_SetRenderDrawColor(renderer, 55, 62, 78, uiAlpha);
    SDL_RenderDrawLine(renderer, 214, baseY + 560, 1066, baseY + 560);
    text.drawCentered(true, "Hold [L + R] (0.8s), press [B], or tap [CLOSE] to return", 640, baseY + 574, muted, uiAlpha);

    SDL_SetRenderDrawBlendMode(renderer, SDL_BLENDMODE_NONE);
}

void initAllVibrationHandles(
    HidVibrationDeviceHandle vibHandheld[2],
    HidVibrationDeviceHandle vibDual[MAX_EXT_SLOTS][2],
    HidVibrationDeviceHandle vibFull[MAX_EXT_SLOTS][2],
    HidVibrationDeviceHandle vibLeft[MAX_EXT_SLOTS][1],
    HidVibrationDeviceHandle vibRight[MAX_EXT_SLOTS][1]
) {
    hidInitializeVibrationDevices(vibHandheld, 2, HidNpadIdType_Handheld, HidNpadStyleTag_NpadHandheld);
    for (int i = 0; i < MAX_EXT_SLOTS; i++) {
        hidInitializeVibrationDevices(vibDual[i],  2, EXT_NPAD_IDS[i], HidNpadStyleTag_NpadJoyDual);
        hidInitializeVibrationDevices(vibFull[i],  2, EXT_NPAD_IDS[i], HidNpadStyleTag_NpadFullKey);
        hidInitializeVibrationDevices(vibLeft[i],  1, EXT_NPAD_IDS[i], HidNpadStyleTag_NpadJoyLeft);
        hidInitializeVibrationDevices(vibRight[i], 1, EXT_NPAD_IDS[i], HidNpadStyleTag_NpadJoyRight);
    }
}

void stopAllVibration(
    HidVibrationDeviceHandle vibHandheld[2],
    HidVibrationDeviceHandle vibDual[MAX_EXT_SLOTS][2],
    HidVibrationDeviceHandle vibFull[MAX_EXT_SLOTS][2],
    HidVibrationDeviceHandle vibLeft[MAX_EXT_SLOTS][1],
    HidVibrationDeviceHandle vibRight[MAX_EXT_SLOTS][1]
) {
    HidVibrationValue stopVal[2] = {{0.0f, 160.0f, 0.0f, 320.0f}, {0.0f, 160.0f, 0.0f, 320.0f}};
    hidSendVibrationValues(vibHandheld, stopVal, 2);
    for (int i = 0; i < MAX_EXT_SLOTS; i++) {
        hidSendVibrationValues(vibDual[i],  stopVal, 2);
        hidSendVibrationValues(vibFull[i],  stopVal, 2);
        hidSendVibrationValues(vibLeft[i],  stopVal, 1);
        hidSendVibrationValues(vibRight[i], stopVal, 1);
    }
}

bool hasDeliberateInput(u64 buttonsDown, const HidAnalogStickState& sL, const HidAnalogStickState& sR) {
    if (buttonsDown != 0) return true;
    constexpr s32 STICK_SWITCH_THRESH = 14000;
    return (std::abs(sL.x) > STICK_SWITCH_THRESH || std::abs(sL.y) > STICK_SWITCH_THRESH ||
            std::abs(sR.x) > STICK_SWITCH_THRESH || std::abs(sR.y) > STICK_SWITCH_THRESH);
}

int main(int argc, char* argv[]) {
    romfsInit();
    hidInitializeTouchScreen();

    NfcScanner nfcScanner;
    nfcScanner.init();

    padConfigureInput(MAX_EXT_SLOTS, HidNpadStyleSet_NpadStandard);
    PadState padHandheld;
    PadState extPads[MAX_EXT_SLOTS];
    padInitialize(&padHandheld, HidNpadIdType_Handheld);
    for (int i = 0; i < MAX_EXT_SLOTS; i++) {
        padInitialize(&extPads[i], EXT_NPAD_IDS[i]);
    }

    HidSixAxisSensorHandle gyroHandheld[1]{};
    HidSixAxisSensorHandle gyroDual[MAX_EXT_SLOTS][2]{};
    HidSixAxisSensorHandle gyroFull[MAX_EXT_SLOTS][1]{};
    HidSixAxisSensorHandle gyroLeft[MAX_EXT_SLOTS][1]{};
    HidSixAxisSensorHandle gyroRight[MAX_EXT_SLOTS][1]{};

    bool hasGyroHandheld = R_SUCCEEDED(hidGetSixAxisSensorHandles(gyroHandheld, 1, HidNpadIdType_Handheld, HidNpadStyleTag_NpadHandheld));
    bool hasGyroDual[MAX_EXT_SLOTS]{};
    bool hasGyroFull[MAX_EXT_SLOTS]{};
    bool hasGyroLeft[MAX_EXT_SLOTS]{};
    bool hasGyroRight[MAX_EXT_SLOTS]{};

    if (hasGyroHandheld) hidStartSixAxisSensor(gyroHandheld[0]);
    for (int i = 0; i < MAX_EXT_SLOTS; i++) {
        hasGyroDual[i]  = R_SUCCEEDED(hidGetSixAxisSensorHandles(gyroDual[i],  2, EXT_NPAD_IDS[i], HidNpadStyleTag_NpadJoyDual));
        hasGyroFull[i]  = R_SUCCEEDED(hidGetSixAxisSensorHandles(gyroFull[i],  1, EXT_NPAD_IDS[i], HidNpadStyleTag_NpadFullKey));
        hasGyroLeft[i]  = R_SUCCEEDED(hidGetSixAxisSensorHandles(gyroLeft[i],  1, EXT_NPAD_IDS[i], HidNpadStyleTag_NpadJoyLeft));
        hasGyroRight[i] = R_SUCCEEDED(hidGetSixAxisSensorHandles(gyroRight[i], 1, EXT_NPAD_IDS[i], HidNpadStyleTag_NpadJoyRight));

        if (hasGyroDual[i]) {
            hidStartSixAxisSensor(gyroDual[i][0]);
            hidStartSixAxisSensor(gyroDual[i][1]);
        }
        if (hasGyroFull[i])  hidStartSixAxisSensor(gyroFull[i][0]);
        if (hasGyroLeft[i])  hidStartSixAxisSensor(gyroLeft[i][0]);
        if (hasGyroRight[i]) hidStartSixAxisSensor(gyroRight[i][0]);
    }

    HidVibrationDeviceHandle vibHandheld[2]{};
    HidVibrationDeviceHandle vibDual[MAX_EXT_SLOTS][2]{};
    HidVibrationDeviceHandle vibFull[MAX_EXT_SLOTS][2]{};
    HidVibrationDeviceHandle vibLeft[MAX_EXT_SLOTS][1]{};
    HidVibrationDeviceHandle vibRight[MAX_EXT_SLOTS][1]{};
    initAllVibrationHandles(vibHandheld, vibDual, vibFull, vibLeft, vibRight);

    SDL_Init(SDL_INIT_VIDEO);
    IMG_Init(IMG_INIT_PNG);
    TTF_Init();

    SDL_Window* window = SDL_CreateWindow("JOYCON TESTER 3000", 0, 0, 1280, 720, 0);
    SDL_Renderer* renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);

    TTF_Font* font = loadAssetFont("font.ttf", 14);
    TTF_Font* fontSmall = loadAssetFont("font.ttf", 11);

    TextRenderer textRenderer;
    textRenderer.init(renderer, font, fontSmall);

    CircleCache circleCache;
    circleCache.init(renderer);

    GlowCache glowCache;
    glowCache.init(renderer);

    SDL_Texture* customBg          = loadAssetTexture(renderer, "controller_base.png");
    SDL_Texture* shellLeftTex      = loadAssetTexture(renderer, "joycon_l_shell.png");
    SDL_Texture* shellRightTex     = loadAssetTexture(renderer, "joycon_r_shell.png");
    SDL_Texture* glyphsLeftTex     = loadAssetTexture(renderer, "joycon_l_glyphs.png");
    SDL_Texture* glyphsRightTex    = loadAssetTexture(renderer, "joycon_r_glyphs.png");
    SDL_Texture* overlayLeftTex    = loadAssetTexture(renderer, "joycon_l_overlay.png");
    SDL_Texture* overlayRightTex   = loadAssetTexture(renderer, "joycon_r_overlay.png");

    SDL_Texture* btnCircleTex      = loadAssetTexture(renderer, "btn_circle_base.png");
    SDL_Texture* stickCapTex       = loadAssetTexture(renderer, "stick_cap.png");

    SDL_Texture* btnZLBaseTex      = loadAssetTexture(renderer, "btn_zl.png");
    SDL_Texture* btnZLGlyphTex     = loadAssetTexture(renderer, "btn_zl_glyph.png");
    SDL_Texture* btnLBaseTex       = loadAssetTexture(renderer, "btn_l.png");
    SDL_Texture* btnLGlyphTex      = loadAssetTexture(renderer, "btn_l_glyph.png");

    SDL_Texture* btnZRBaseTex      = loadAssetTexture(renderer, "btn_zr.png");
    SDL_Texture* btnZRGlyphTex     = loadAssetTexture(renderer, "btn_zr_glyph.png");
    SDL_Texture* btnRBaseTex       = loadAssetTexture(renderer, "btn_r.png");
    SDL_Texture* btnRGlyphTex      = loadAssetTexture(renderer, "btn_r_glyph.png");

    SDL_Texture* btnRailLBaseTex   = loadAssetTexture(renderer, "btn_rail_l.png");
    SDL_Texture* btnRailLGlyphTex  = loadAssetTexture(renderer, "btn_rail_l_glyph.png");
    SDL_Texture* btnRailRBaseTex   = loadAssetTexture(renderer, "btn_rail_r.png");
    SDL_Texture* btnRailRGlyphTex  = loadAssetTexture(renderer, "btn_rail_r_glyph.png");

    SDL_Texture* glowZLTex         = GlowCache::loadCustomGlow(renderer, "glow_zl.png");
    SDL_Texture* glowLTex          = GlowCache::loadCustomGlow(renderer, "glow_l.png");
    SDL_Texture* glowZRTex         = GlowCache::loadCustomGlow(renderer, "glow_zr.png");
    SDL_Texture* glowRTex          = GlowCache::loadCustomGlow(renderer, "glow_r.png");
    SDL_Texture* glowRailLTex      = GlowCache::loadCustomGlow(renderer, "glow_rail_l.png");
    SDL_Texture* glowRailRTex      = GlowCache::loadCustomGlow(renderer, "glow_rail_r.png");

    StickMetrics leftMetrics, rightMetrics;
    StickTrailTracker leftTrail, rightTrail;
    StickDriftTracker leftDrift, rightDrift;
    StickTravelTracker leftTravel, rightTravel;
    PollingMonitor pollingMonitor;
    InputHistoryTracker inputHistory;

    int rumbleMode = 0;
    u32 frameCounter = 0;
    u32 prevStyleH = 0;
    u32 prevExtStyles[MAX_EXT_SLOTS]{};
    u32 prevExtAttrs[MAX_EXT_SLOTS]{};
    bool wasVibrating = false;
    bool showGuide = false;
    bool prevTouchDown = false;
    int activeSource = -1;
    int prevActiveSource = -99;
    u32 prevActiveModeSig = 0xFFFFFFFF;
    bool prevWasWirelessJoyCon = false;
    bool prevWasHandheld = false;
    float detachGraceMs = 0.0f;

    // Animation state variables (zero allocations)
    float elapsedSec = 0.0f;
    float textRefreshAccumMs = 80.0f;
    float leftCtrlSlide  = 0.0f;
    float rightCtrlSlide = 0.0f;
    float leftFlyBoost   = 0.0f;
    float rightFlyBoost  = 0.0f;
    float leftRailSlide  = 0.0f;
    float rightRailSlide = 0.0f;
    float wirelessPopShake = 0.0f;
    float wirelessShakePhase = 0.0f;
    float guideModalAnim = 0.0f;
    float smoothRumbleL  = 0.0f;
    float smoothRumbleR  = 0.0f;
    float rumblePhaseL   = 0.0f;
    float rumblePhaseR   = 0.0f;

    char strLX[24] = "X: +0.000";
    char strLY[24] = "Y: +0.000";
    char strRX[24] = "X: +0.000";
    char strRY[24] = "Y: +0.000";
    char strCircL[32] = "Circ. Err: 0.0%";
    char strCircR[32] = "Circ. Err: 0.0%";
    char strDriftL[48] = "Rest: -- (Moving)";
    char strDriftR[48] = "Rest: -- (Moving)";
    SDL_Color colDriftL{150, 160, 180, 255};
    SDL_Color colDriftR{150, 160, 180, 255};
    char strGyroSingle[48] = "G: +0.0  +0.0  +0.0";
    char strAccelSingle[48] = "A: +0.0  +0.0  +0.0";
    char strGyroDualL[48] = "G:+0.0,+0.0,+0.0";
    char strAccelDualL[48] = "A:+0.0,+0.0,+0.0";
    char strGyroDualR[48] = "G:+0.0,+0.0,+0.0";
    char strAccelDualR[48] = "A:+0.0,+0.0,+0.0";
    char strSweepSub[32] = "Sweep: 90Hz";

    constexpr float HOLD_ACTION_MS = 800.0f;
    constexpr float HOLD_EXIT_MS   = 1200.0f;
    u64 prevLoopTick = armGetSystemTick();
    float holdMinusMs  = 0.0f;
    float holdPlusMs   = 0.0f;
    float holdNfcMs    = 0.0f;
    float holdGuideMs  = 0.0f;
    float holdExitMs   = 0.0f;
    float holdSecretMs = 0.0f;
    bool showSecretWatermark = false;
    bool minusTriggered = false;
    bool plusTriggered  = false;
    bool nfcTriggered   = false;
    bool guideTriggered = false;

    enum BtnGlowIdx {
        G_ZL = 0, G_L, G_ZR, G_R,
        G_L_SL, G_L_SR, G_R_SR, G_R_SL,
        G_MINUS, G_PLUS,
        G_UP, G_DOWN, G_LEFT, G_RIGHT,
        G_X, G_B, G_Y, G_A,
        G_STICK_L, G_STICK_R,
        G_COUNT
    };
    std::array<float, G_COUNT> btnGlow{};
    std::array<float, G_COUNT> btnPress{};

    SDL_Color defaultCyan     = {0, 195, 227, 255};
    SDL_Color defaultCoral    = {255, 69, 84, 255};
    SDL_Color defaultProShell = {54, 60, 72, 255};
    SDL_Color defaultBtn      = {34, 38, 48, 255};
    SDL_Color white           = {235, 240, 248, 255};
    SDL_Color muted           = {150, 160, 180, 255};

    SDL_Color leftMainColor  = defaultCyan;
    SDL_Color leftSubColor   = defaultBtn;
    SDL_Color rightMainColor = defaultCoral;
    SDL_Color rightSubColor  = defaultBtn;
    bool hasLeftColor  = false;
    bool hasRightColor = false;

    // Remember last known Handheld SPI colors & battery so an attached Joy-Con keeps its real shell color
    // even after Horizon OS drops NpadHandheld when the other Joy-Con is detached.
    SDL_Color cachedHandheldMainL = defaultCyan;
    SDL_Color cachedHandheldSubL  = defaultBtn;
    SDL_Color cachedHandheldMainR = defaultCoral;
    SDL_Color cachedHandheldSubR  = defaultBtn;
    bool hasCachedHandheldColorL = false;
    bool hasCachedHandheldColorR = false;
    HidPowerInfo cachedHandheldPwrL{}, cachedHandheldPwrR{};
    bool hasCachedHandheldPwr = false;

    HidPowerInfo pwrL{}, pwrR{};
    bool validPwrL = false;
    bool validPwrR = false;

    HidAnalogStickState prevStickL{0, 0};
    HidAnalogStickState prevStickR{0, 0};

    while (appletMainLoop()) {
        frameCounter++;
        u64 nowTick = armGetSystemTick();
        float dtMs = std::clamp(static_cast<float>(armTicksToNs(nowTick - prevLoopTick)) / 1000000.0f, 0.0f, 100.0f);
        float dtSec = dtMs * 0.001f;
        elapsedSec += dtSec;
        prevLoopTick = nowTick;

        auto stepBtnAnim = [&](BtnGlowIdx idx, bool pressed) {
            if (pressed) {
                btnGlow[idx] = 1.0f;
                btnPress[idx] += (1.0f - btnPress[idx]) * expSmoothingFactor(dtSec, 32.0f);
            } else {
                btnGlow[idx] *= std::exp(-dtSec * 14.0f);
                if (btnGlow[idx] < 0.005f) btnGlow[idx] = 0.0f;
                btnPress[idx] *= std::exp(-dtSec * 22.0f);
                if (btnPress[idx] < 0.005f) btnPress[idx] = 0.0f;
            }
        };

        padUpdate(&padHandheld);
        u32 styleH = padGetStyleSet(&padHandheld);
        u64 kHeldH = padGetButtons(&padHandheld);
        u64 kDownH = padGetButtonsDown(&padHandheld);
        HidAnalogStickState stickHL = padGetStickPos(&padHandheld, 0);
        HidAnalogStickState stickHR = padGetStickPos(&padHandheld, 1);

        u32 extStyles[MAX_EXT_SLOTS]{};
        u32 extAttrs[MAX_EXT_SLOTS]{};
        u64 kHeldExt[MAX_EXT_SLOTS]{};
        u64 kDownExt[MAX_EXT_SLOTS]{};
        HidAnalogStickState stickExtL[MAX_EXT_SLOTS]{};
        HidAnalogStickState stickExtR[MAX_EXT_SLOTS]{};

        u64 kHeldAll = kHeldH;
        u64 kDownAll = kDownH;
        bool stylesChanged = (styleH != prevStyleH);
        bool attrsChanged = false;

        int wirelessLeftSlot  = -1;
        int wirelessRightSlot = -1;

        for (int i = 0; i < MAX_EXT_SLOTS; i++) {
            padUpdate(&extPads[i]);
            extStyles[i] = padGetStyleSet(&extPads[i]);
            extAttrs[i]  = padGetAttributes(&extPads[i]);
            kHeldExt[i]  = padGetButtons(&extPads[i]);
            kDownExt[i]  = padGetButtonsDown(&extPads[i]);
            stickExtL[i] = padGetStickPos(&extPads[i], 0);
            stickExtR[i] = padGetStickPos(&extPads[i], 1);

            kHeldAll |= kHeldExt[i];
            kDownAll |= kDownExt[i];

            u32 st = extStyles[i];
            u32 attr = extAttrs[i];
            bool leftWired  = (attr & HidNpadAttribute_IsLeftWired) != 0;
            bool rightWired = (attr & HidNpadAttribute_IsRightWired) != 0;

            if (st & HidNpadStyleTag_NpadJoyDual) {
                bool lConn = (attr & HidNpadAttribute_IsLeftConnected) != 0;
                bool rConn = (attr & HidNpadAttribute_IsRightConnected) != 0;
                if (!lConn && !rConn) {
                    lConn = true;
                    rConn = true;
                }
                if (lConn && !leftWired && wirelessLeftSlot == -1)   wirelessLeftSlot = i;
                if (rConn && !rightWired && wirelessRightSlot == -1) wirelessRightSlot = i;
            } else if ((st & HidNpadStyleTag_NpadJoyLeft) && !leftWired) {
                if (wirelessLeftSlot == -1) wirelessLeftSlot = i;
            } else if ((st & HidNpadStyleTag_NpadJoyRight) && !rightWired) {
                if (wirelessRightSlot == -1) wirelessRightSlot = i;
            }

            if (st != prevExtStyles[i]) {
                stylesChanged = true;
                if (prevExtStyles[i] == 0 && st != 0) {
                    activeSource = i;
                }
            }
            if (attr != prevExtAttrs[i]) {
                attrsChanged = true;
            }
        }

        bool hasHandheld = (styleH & HidNpadStyleTag_NpadHandheld) != 0;
        bool isUndocked  = (appletGetOperationMode() == AppletOperationMode_Handheld);

        for (int i = 0; i < MAX_EXT_SLOTS; i++) {
            if (extStyles[i] != 0 && hasDeliberateInput(kDownExt[i], stickExtL[i], stickExtR[i])) {
                activeSource = i;
                break;
            }
        }
        if (hasHandheld && hasDeliberateInput(kDownH, stickHL, stickHR)) {
            activeSource = -1;
        }

        if (activeSource >= 0 && activeSource < MAX_EXT_SLOTS) {
            if (extStyles[activeSource] == 0) {
                activeSource = -1;
            }
        }
        if (activeSource == -1 && !hasHandheld) {
            for (int i = 0; i < MAX_EXT_SLOTS; i++) {
                if (extStyles[i] != 0) {
                    activeSource = i;
                    break;
                }
            }
        } else if (activeSource == -1 && hasHandheld && frameCounter == 1) {
            for (int i = 0; i < MAX_EXT_SLOTS; i++) {
                if (extStyles[i] != 0) {
                    activeSource = i;
                    break;
                }
            }
        }

        bool usingFullKey = (activeSource >= 0 && activeSource < MAX_EXT_SLOTS &&
                             (extStyles[activeSource] & HidNpadStyleTag_NpadFullKey));

        bool isHandheld        = false;
        bool leftAttachedOnly  = false;
        bool rightAttachedOnly = false;
        bool isFullKey         = false;
        int  activeFullSlot    = -1;
        bool isDualDetached    = false;
        int  activeDualSlot    = -1;
        bool hasSplitPair      = false;
        int  splitLeftSlot     = -1;
        int  splitRightSlot    = -1;
        bool singleLeft        = false;
        bool singleRight       = false;
        int  singleSlot        = -1;

        u64 kHeld = 0;
        u64 kDown = 0;
        HidAnalogStickState stickL{0, 0};
        HidAnalogStickState stickR{0, 0};

        if (hasHandheld && !usingFullKey && !(wirelessLeftSlot != -1 && wirelessRightSlot != -1)) {
            isHandheld    = true;
            detachGraceMs = 0.0f;
            kHeld         = kHeldH;
            kDown         = kDownH;
            stickL        = stickHL;
            stickR        = stickHR;
        } else if (usingFullKey) {
            isFullKey      = true;
            activeFullSlot = activeSource;
            detachGraceMs  = 0.0f;
            kHeld          = kHeldExt[activeSource];
            kDown          = kDownExt[activeSource];
            stickL         = stickExtL[activeSource];
            stickR         = stickExtR[activeSource];
        } else if (wirelessLeftSlot != -1 && wirelessRightSlot != -1) {
            // BOTH Joy-Cons are detached -> Wireless Dual Joy-Con Mode!
            detachGraceMs = 0.0f;
            if (wirelessLeftSlot == wirelessRightSlot) {
                isDualDetached = true;
                activeDualSlot = wirelessLeftSlot;
                kHeld          = kHeldExt[activeDualSlot];
                kDown          = kDownExt[activeDualSlot];
                stickL         = stickExtL[activeDualSlot];
                stickR         = stickExtR[activeDualSlot];
            } else {
                hasSplitPair   = true;
                splitLeftSlot  = wirelessLeftSlot;
                splitRightSlot = wirelessRightSlot;
                kHeld          = (kHeldExt[splitLeftSlot] & LEFT_JOYCON_MASK) | (kHeldExt[splitRightSlot] & RIGHT_JOYCON_MASK);
                kDown          = (kDownExt[splitLeftSlot] & LEFT_JOYCON_MASK) | (kDownExt[splitRightSlot] & RIGHT_JOYCON_MASK);
                stickL         = stickExtL[splitLeftSlot];
                stickR         = stickExtR[splitRightSlot];
            }
        } else if (wirelessRightSlot != -1 && wirelessLeftSlot == -1) {
            detachGraceMs = 0.0f;
            if (isUndocked) {
                leftAttachedOnly = true;
                kHeld  = 0;
                kDown  = 0;
                stickL = HidAnalogStickState{0, 0};
                stickR = HidAnalogStickState{0, 0};
            } else {
                singleRight = true;
                singleSlot  = wirelessRightSlot;
                kHeld       = kHeldExt[singleSlot];
                kDown       = kDownExt[singleSlot];
                stickR      = stickExtR[singleSlot];
            }
        } else if (wirelessLeftSlot != -1 && wirelessRightSlot == -1) {
            detachGraceMs = 0.0f;
            if (isUndocked) {
                rightAttachedOnly = true;
                kHeld  = 0;
                kDown  = 0;
                stickL = HidAnalogStickState{0, 0};
                stickR = HidAnalogStickState{0, 0};
            } else {
                singleLeft = true;
                singleSlot = wirelessLeftSlot;
                kHeld      = kHeldExt[singleSlot];
                kDown      = kDownExt[singleSlot];
                stickL     = stickExtL[singleSlot];
            }
        } else if (isUndocked && (prevWasHandheld || detachGraceMs > 0.0f) && detachGraceMs < 1200.0f) {
            detachGraceMs += dtMs;
            isHandheld = true;
        }

        bool showLeftController  = isHandheld || leftAttachedOnly || isDualDetached || isFullKey || hasSplitPair || singleLeft;
        bool showRightController = isHandheld || rightAttachedOnly || isDualDetached || isFullKey || hasSplitPair || singleRight;

        bool isWirelessJoyConMode = (isDualDetached || hasSplitPair || singleLeft || singleRight) &&
                                    !leftAttachedOnly && !rightAttachedOnly && !isHandheld && !isFullKey;

        bool showLeftRail  = isWirelessJoyConMode && showLeftController;
        bool showRightRail = isWirelessJoyConMode && showRightController;

        u32 activeModeSig =
            (isHandheld ? 0x01 : 0) |
            (isFullKey ? 0x02 : 0) |
            (isDualDetached ? 0x04 : 0) |
            (hasSplitPair ? 0x08 : 0) |
            (singleLeft ? 0x10 : 0) |
            (singleRight ? 0x20 : 0) |
            (leftAttachedOnly ? 0x40 : 0) |
            (rightAttachedOnly ? 0x80 : 0) |
            (static_cast<u32>(activeSource + 2) << 12) |
            (static_cast<u32>(splitLeftSlot + 2) << 18) |
            (static_cast<u32>(splitRightSlot + 2) << 24);

        bool activeControllerSwitched = (activeSource != prevActiveSource) || (activeModeSig != prevActiveModeSig);
        if (activeControllerSwitched) {
            if (leftAttachedOnly && !showRightController) {
                rightFlyBoost = 1.0f;
            }
            if (rightAttachedOnly && !showLeftController) {
                leftFlyBoost = 1.0f;
            }

            if (isWirelessJoyConMode && !prevWasWirelessJoyCon) {
                wirelessPopShake = 1.0f;
                wirelessShakePhase = 0.0f;
            }

            leftMetrics.reset();
            rightMetrics.reset();
            leftTrail.reset();
            rightTrail.reset();
            leftDrift.reset();
            rightDrift.reset();
            leftTravel.reset();
            rightTravel.reset();
            pollingMonitor.reset();
            inputHistory.reset();

            textRefreshAccumMs = 80.0f;

            rumbleMode = 0;
            if (wasVibrating) {
                stopAllVibration(vibHandheld, vibDual, vibFull, vibLeft, vibRight);
                wasVibrating = false;
            }
            if (nfcScanner.isScanning()) {
                nfcScanner.stopScan();
            }

            prevWasWirelessJoyCon = isWirelessJoyConMode;
            prevActiveSource = activeSource;
            prevActiveModeSig = activeModeSig;
        }
        prevWasHandheld = isHandheld;

        if (stylesChanged || attrsChanged || activeControllerSwitched || (frameCounter % 30 == 1)) {
            HidNpadControllerColor spiL{0, 0}, spiR{0, 0};

            if (showLeftController) {
                hasLeftColor  = false;
                leftMainColor = isFullKey ? defaultProShell : defaultCyan;
                leftSubColor  = defaultBtn;
            }
            if (showRightController) {
                hasRightColor  = false;
                rightMainColor = isFullKey ? defaultProShell : defaultCoral;
                rightSubColor  = defaultBtn;
            }

            pwrL = HidPowerInfo{};
            pwrR = HidPowerInfo{};
            validPwrL = false;
            validPwrR = false;

            if (isHandheld) {
                if (hasHandheld && R_SUCCEEDED(hidGetNpadControllerColorSplit(HidNpadIdType_Handheld, &spiL, &spiR))) {
                    if (tryUnpackHorizonColor(spiL.main, leftMainColor)) {
                        hasLeftColor = true;
                        tryUnpackHorizonColor(spiL.sub, leftSubColor);
                        cachedHandheldMainL = leftMainColor;
                        cachedHandheldSubL  = leftSubColor;
                        hasCachedHandheldColorL = true;
                    }
                    if (tryUnpackHorizonColor(spiR.main, rightMainColor)) {
                        hasRightColor = true;
                        tryUnpackHorizonColor(spiR.sub, rightSubColor);
                        cachedHandheldMainR = rightMainColor;
                        cachedHandheldSubR  = rightSubColor;
                        hasCachedHandheldColorR = true;
                    }
                } else {
                    if (hasCachedHandheldColorL) {
                        leftMainColor = cachedHandheldMainL;
                        leftSubColor  = cachedHandheldSubL;
                        hasLeftColor  = true;
                    }
                    if (hasCachedHandheldColorR) {
                        rightMainColor = cachedHandheldMainR;
                        rightSubColor  = cachedHandheldSubR;
                        hasRightColor  = true;
                    }
                }
                if (hasHandheld) {
                    hidGetNpadPowerInfoSplit(HidNpadIdType_Handheld, &pwrL, &pwrR);
                    cachedHandheldPwrL = pwrL;
                    cachedHandheldPwrR = pwrR;
                    hasCachedHandheldPwr = true;
                    validPwrL = true;
                    validPwrR = true;
                } else if (hasCachedHandheldPwr) {
                    pwrL = cachedHandheldPwrL;
                    pwrR = cachedHandheldPwrR;
                    validPwrL = true;
                    validPwrR = true;
                }
            } else if (leftAttachedOnly) {
                if (hasCachedHandheldColorL) {
                    leftMainColor = cachedHandheldMainL;
                    leftSubColor  = cachedHandheldSubL;
                    hasLeftColor  = true;
                }
                if (hasCachedHandheldPwr) {
                    pwrL = cachedHandheldPwrL;
                    validPwrL = true;
                }
            } else if (rightAttachedOnly) {
                if (hasCachedHandheldColorR) {
                    rightMainColor = cachedHandheldMainR;
                    rightSubColor  = cachedHandheldSubR;
                    hasRightColor  = true;
                }
                if (hasCachedHandheldPwr) {
                    pwrR = cachedHandheldPwrR;
                    validPwrR = true;
                }
            } else if (isFullKey && activeFullSlot >= 0) {
                if (R_SUCCEEDED(hidGetNpadControllerColorSingle(EXT_NPAD_IDS[activeFullSlot], &spiL))) {
                    if (tryUnpackHorizonColor(spiL.main, leftMainColor)) {
                        hasLeftColor = true;
                        hasRightColor = true;
                        rightMainColor = leftMainColor;
                        if (tryUnpackHorizonColor(spiL.sub, leftSubColor)) {
                            rightSubColor = leftSubColor;
                        }
                    }
                }
                hidGetNpadPowerInfoSingle(EXT_NPAD_IDS[activeFullSlot], &pwrL);
                validPwrL = true;
            } else if (isDualDetached && activeDualSlot >= 0) {
                if (R_SUCCEEDED(hidGetNpadControllerColorSplit(EXT_NPAD_IDS[activeDualSlot], &spiL, &spiR))) {
                    if (tryUnpackHorizonColor(spiL.main, leftMainColor)) {
                        hasLeftColor = true;
                        tryUnpackHorizonColor(spiL.sub, leftSubColor);
                    }
                    if (tryUnpackHorizonColor(spiR.main, rightMainColor)) {
                        hasRightColor = true;
                        tryUnpackHorizonColor(spiR.sub, rightSubColor);
                    }
                }
                hidGetNpadPowerInfoSplit(EXT_NPAD_IDS[activeDualSlot], &pwrL, &pwrR);
                validPwrL = true;
                validPwrR = true;
            } else if (hasSplitPair) {
                if (R_SUCCEEDED(hidGetNpadControllerColorSingle(EXT_NPAD_IDS[splitLeftSlot], &spiL))) {
                    if (tryUnpackHorizonColor(spiL.main, leftMainColor)) {
                        hasLeftColor = true;
                        tryUnpackHorizonColor(spiL.sub, leftSubColor);
                    }
                }
                if (R_SUCCEEDED(hidGetNpadControllerColorSingle(EXT_NPAD_IDS[splitRightSlot], &spiR))) {
                    if (tryUnpackHorizonColor(spiR.main, rightMainColor)) {
                        hasRightColor = true;
                        tryUnpackHorizonColor(spiR.sub, rightSubColor);
                    }
                }
                hidGetNpadPowerInfoSingle(EXT_NPAD_IDS[splitLeftSlot], &pwrL);
                hidGetNpadPowerInfoSingle(EXT_NPAD_IDS[splitRightSlot], &pwrR);
                validPwrL = true;
                validPwrR = true;
            } else if (singleLeft && singleSlot >= 0) {
                if (R_SUCCEEDED(hidGetNpadControllerColorSingle(EXT_NPAD_IDS[singleSlot], &spiL))) {
                    if (tryUnpackHorizonColor(spiL.main, leftMainColor)) {
                        hasLeftColor = true;
                        tryUnpackHorizonColor(spiL.sub, leftSubColor);
                    }
                }
                hidGetNpadPowerInfoSingle(EXT_NPAD_IDS[singleSlot], &pwrL);
                validPwrL = true;
            } else if (singleRight && singleSlot >= 0) {
                if (R_SUCCEEDED(hidGetNpadControllerColorSingle(EXT_NPAD_IDS[singleSlot], &spiR))) {
                    if (tryUnpackHorizonColor(spiR.main, rightMainColor)) {
                        hasRightColor = true;
                        tryUnpackHorizonColor(spiR.sub, rightSubColor);
                    }
                }
                hidGetNpadPowerInfoSingle(EXT_NPAD_IDS[singleSlot], &pwrR);
                validPwrR = true;
            }
        }

        if (stylesChanged) {
            initAllVibrationHandles(vibHandheld, vibDual, vibFull, vibLeft, vibRight);
            if (hasGyroHandheld) hidStartSixAxisSensor(gyroHandheld[0]);
            for (int i = 0; i < MAX_EXT_SLOTS; i++) {
                if (hasGyroDual[i]) {
                    hidStartSixAxisSensor(gyroDual[i][0]);
                    hidStartSixAxisSensor(gyroDual[i][1]);
                }
                if (hasGyroFull[i])  hidStartSixAxisSensor(gyroFull[i][0]);
                if (hasGyroLeft[i])  hidStartSixAxisSensor(gyroLeft[i][0]);
                if (hasGyroRight[i]) hidStartSixAxisSensor(gyroRight[i][0]);
            }
            prevStyleH = styleH;
        }
        for (int i = 0; i < MAX_EXT_SLOTS; i++) {
            prevExtStyles[i] = extStyles[i];
            prevExtAttrs[i]  = extAttrs[i];
        }

        bool plusHeld  = (kHeldAll & HidNpadButton_Plus) != 0;
        bool minusHeld = (kHeldAll & HidNpadButton_Minus) != 0;
        bool bothPlusMinus = plusHeld && minusHeld;

        bool singleJoyExitCombo =
            ((kHeldAll & HidNpadButton_LeftSL) && (kHeldAll & HidNpadButton_LeftSR) && (kHeldAll & HidNpadButton_StickL)) ||
            ((kHeldAll & HidNpadButton_RightSL) && (kHeldAll & HidNpadButton_RightSR) && (kHeldAll & HidNpadButton_StickR));

        bool exitComboHeld = bothPlusMinus || singleJoyExitCombo;

        constexpr u64 SECRET_COMBO = HidNpadButton_L | HidNpadButton_R | HidNpadButton_ZL | HidNpadButton_ZR;
        bool secretComboHeld = ((kHeldAll & SECRET_COMBO) == SECRET_COMBO);
        if (secretComboHeld) {
            holdSecretMs += dtMs;
            if (holdSecretMs >= 2000.0f) {
                showSecretWatermark = true;
            }
        } else {
            holdSecretMs = 0.0f;
        }

        bool guideComboHeld =
            ((kHeldAll & HidNpadButton_L) && (kHeldAll & HidNpadButton_R) && !secretComboHeld) ||
            (((kHeldAll & HidNpadButton_LeftSL) && (kHeldAll & HidNpadButton_LeftSR)) && !(kHeldAll & HidNpadButton_StickL)) ||
            (((kHeldAll & HidNpadButton_RightSL) && (kHeldAll & HidNpadButton_RightSR)) && !(kHeldAll & HidNpadButton_StickR));

        bool nfcComboHeld = ((kHeld & HidNpadButton_StickL) != 0) && ((kHeld & HidNpadButton_StickR) != 0);

        if (exitComboHeld) {
            holdExitMs += dtMs;
            if (holdExitMs >= HOLD_EXIT_MS) {
                break;
            }
        } else {
            holdExitMs = 0.0f;
        }

        if (guideComboHeld && !exitComboHeld) {
            holdGuideMs += dtMs;
            if (holdGuideMs >= HOLD_ACTION_MS && !guideTriggered) {
                showGuide = !showGuide;
                guideTriggered = true;
            }
        } else {
            holdGuideMs = 0.0f;
            guideTriggered = false;
        }

        if (showGuide && (kDownAll & HidNpadButton_B)) {
            showGuide = false;
        }

        if (!showGuide && !exitComboHeld) {
            if (nfcComboHeld) {
                holdNfcMs += dtMs;
                if (holdNfcMs >= HOLD_ACTION_MS && !nfcTriggered) {
                    nfcScanner.toggleScan();
                    nfcTriggered = true;
                }
            } else {
                holdNfcMs = 0.0f;
                nfcTriggered = false;
            }

            if (minusHeld) {
                holdMinusMs += dtMs;
                if (holdMinusMs >= HOLD_ACTION_MS && !minusTriggered) {
                    leftMetrics.reset();
                    rightMetrics.reset();
                    leftTrail.reset();
                    rightTrail.reset();
                    leftDrift.reset();
                    rightDrift.reset();
                    leftTravel.reset();
                    rightTravel.reset();
                    inputHistory.reset();
                    textRefreshAccumMs = 80.0f;
                    minusTriggered = true;
                }
            } else {
                holdMinusMs = 0.0f;
                minusTriggered = false;
            }

            if (plusHeld) {
                holdPlusMs += dtMs;
                if (holdPlusMs >= HOLD_ACTION_MS && !plusTriggered) {
                    rumbleMode = (rumbleMode + 1) % 5;
                    plusTriggered = true;
                }
            } else {
                holdPlusMs = 0.0f;
                plusTriggered = false;
            }
        } else {
            holdMinusMs = 0.0f;
            holdPlusMs = 0.0f;
            holdNfcMs = 0.0f;
            if (!minusHeld) minusTriggered = false;
            if (!plusHeld) plusTriggered = false;
            if (!nfcComboHeld) nfcTriggered = false;
        }

        HidTouchScreenState touchState = {0};
        bool touchActive = hidGetTouchScreenStates(&touchState, 1) && (touchState.count > 0);
        if (touchActive && !prevTouchDown) {
            int tx = touchState.touches[0].x;
            int ty = touchState.touches[0].y;
            if (showGuide) {
                bool hitClose = (tx >= 965 && tx <= 1080 && ty >= 58 && ty <= 102);
                bool hitOutside = (tx < 190 || tx > 1090 || ty < 56 || ty > 664);
                if (hitClose || hitOutside) {
                    showGuide = false;
                }
            } else {
                if (tx >= 644 && tx <= 904 && ty >= 77 && ty <= 109) {
                    nfcScanner.toggleScan();
                }
            }
        }
        prevTouchDown = touchActive;

        nfcScanner.update();

        HidSixAxisSensorState sixAxisSingle = {0};
        HidSixAxisSensorState sixAxisDualL = {0};
        HidSixAxisSensorState sixAxisDualR = {0};
        bool showDualGyroBoxes = isWirelessJoyConMode && showLeftController && showRightController;
        u64 activeSampleNum = 0;

        if (isDualDetached && activeDualSlot >= 0 && hasGyroDual[activeDualSlot]) {
            hidGetSixAxisSensorStates(gyroDual[activeDualSlot][0], &sixAxisDualL, 1);
            hidGetSixAxisSensorStates(gyroDual[activeDualSlot][1], &sixAxisDualR, 1);
            activeSampleNum = std::max(sixAxisDualL.sampling_number, sixAxisDualR.sampling_number);
        } else if (hasSplitPair) {
            if (hasGyroLeft[splitLeftSlot])   hidGetSixAxisSensorStates(gyroLeft[splitLeftSlot][0], &sixAxisDualL, 1);
            if (hasGyroRight[splitRightSlot]) hidGetSixAxisSensorStates(gyroRight[splitRightSlot][0], &sixAxisDualR, 1);
            activeSampleNum = std::max(sixAxisDualL.sampling_number, sixAxisDualR.sampling_number);
        } else if (isHandheld && hasGyroHandheld) {
            hidGetSixAxisSensorStates(gyroHandheld[0], &sixAxisSingle, 1);
            activeSampleNum = sixAxisSingle.sampling_number;
        } else if (isFullKey && activeFullSlot >= 0 && hasGyroFull[activeFullSlot]) {
            hidGetSixAxisSensorStates(gyroFull[activeFullSlot][0], &sixAxisSingle, 1);
            activeSampleNum = sixAxisSingle.sampling_number;
        } else if (singleLeft && singleSlot >= 0 && hasGyroLeft[singleSlot]) {
            hidGetSixAxisSensorStates(gyroLeft[singleSlot][0], &sixAxisSingle, 1);
            activeSampleNum = sixAxisSingle.sampling_number;
        } else if (singleRight && singleSlot >= 0 && hasGyroRight[singleSlot]) {
            hidGetSixAxisSensorStates(gyroRight[singleSlot][0], &sixAxisSingle, 1);
            activeSampleNum = sixAxisSingle.sampling_number;
        }

        bool inputStateChanged = (kDown != 0) ||
            (stickL.x != prevStickL.x) || (stickL.y != prevStickL.y) ||
            (stickR.x != prevStickR.x) || (stickR.y != prevStickR.y);
        prevStickL = stickL;
        prevStickR = stickR;

        pollingMonitor.update(activeSampleNum, inputStateChanged, dtMs);

        float ampL = 0.0f, ampR = 0.0f;
        float freqL = 160.0f, freqR = 320.0f;

        if (!showGuide && !nfcScanner.isScanning() && !leftAttachedOnly && !rightAttachedOnly) {
            if (rumbleMode == 1) {
                if (kHeld & (HidNpadButton_ZL | HidNpadButton_LeftSL)) ampL = 0.65f;
                if (kHeld & (HidNpadButton_ZR | HidNpadButton_RightSR)) ampR = 0.65f;
            } else if (rumbleMode == 2) {
                ampL = 0.60f;
            } else if (rumbleMode == 3) {
                ampR = 0.60f;
            } else if (rumbleMode == 4) {
                float wave = 0.5f + 0.5f * std::sin(elapsedSec * 4.8f);
                float sweepFreq = 90.0f + wave * 280.0f;
                ampL = 0.55f;
                ampR = 0.55f;
                freqL = sweepFreq;
                freqR = sweepFreq;
            }
        }

        if (!showLeftController)  ampL = 0.0f;
        if (!showRightController) ampR = 0.0f;

        smoothRumbleL += (ampL - smoothRumbleL) * expSmoothingFactor(dtSec, 24.0f);
        smoothRumbleR += (ampR - smoothRumbleR) * expSmoothingFactor(dtSec, 24.0f);
        if (smoothRumbleL < 0.005f) smoothRumbleL = 0.0f;
        if (smoothRumbleR < 0.005f) smoothRumbleR = 0.0f;

        // Advance per-Joy-Con vibration oscillation phase modulated by HD Rumble frequency
        if (smoothRumbleL > 0.005f) {
            rumblePhaseL += dtSec * (52.0f + freqL * 0.15f);
            if (rumblePhaseL > 200.0f * PI) rumblePhaseL -= 200.0f * PI;
        } else {
            rumblePhaseL = 0.0f;
        }

        if (smoothRumbleR > 0.005f) {
            rumblePhaseR += dtSec * (52.0f + freqR * 0.15f);
            if (rumblePhaseR > 200.0f * PI) rumblePhaseR -= 200.0f * PI;
        } else {
            rumblePhaseR = 0.0f;
        }

        bool isVibratingNow = (ampL > 0.001f || ampR > 0.001f);
        if (isVibratingNow || wasVibrating) {
            HidVibrationValue vibValues[2] = {
                {ampL, freqL, ampL * 0.4f, freqL * 2.0f},
                {ampR * 0.4f, freqR * 0.5f, ampR, freqR}
            };
            HidVibrationValue singleR = {ampR, freqR, ampR * 0.4f, freqR * 2.0f};

            if (isDualDetached && activeDualSlot >= 0) {
                hidSendVibrationValues(vibDual[activeDualSlot], vibValues, 2);
            } else if (isFullKey && activeFullSlot >= 0) {
                hidSendVibrationValues(vibFull[activeFullSlot], vibValues, 2);
            } else if (isHandheld && hasHandheld) {
                hidSendVibrationValues(vibHandheld, vibValues, 2);
            } else if (hasSplitPair) {
                hidSendVibrationValues(vibLeft[splitLeftSlot], &vibValues[0], 1);
                hidSendVibrationValues(vibRight[splitRightSlot], &singleR, 1);
            } else if (singleLeft && singleSlot >= 0) {
                hidSendVibrationValues(vibLeft[singleSlot], &vibValues[0], 1);
            } else if (singleRight && singleSlot >= 0) {
                hidSendVibrationValues(vibRight[singleSlot], &singleR, 1);
            }
            wasVibrating = isVibratingNow;
        }

        float normLX = stickL.x / 32767.0f;
        float normLY = -stickL.y / 32767.0f;
        float normRX = stickR.x / 32767.0f;
        float normRY = -stickR.y / 32767.0f;

        if (!showGuide) {
            leftMetrics.update(normLX, normLY);
            rightMetrics.update(normRX, normRY);
            leftTrail.update(normLX, normLY, dtMs);
            rightTrail.update(normRX, normRY, dtMs);
            leftDrift.update(normLX, normLY, dtMs);
            rightDrift.update(normRX, normRY, dtMs);
            leftTravel.update(normLX, normLY, dtSec);
            rightTravel.update(normRX, normRY, dtSec);
            inputHistory.update(kDown, dtSec);
        } else {
            inputHistory.update(0, dtSec);
        }

        // Throttle numeric telemetry string formatting to 12.5 Hz (every 80ms)
        textRefreshAccumMs += dtMs;
        if (textRefreshAccumMs >= 80.0f) {
            textRefreshAccumMs = 0.0f;

            std::snprintf(strLX, sizeof(strLX), "X: %+.3f", normLX);
            std::snprintf(strLY, sizeof(strLY), "Y: %+.3f", -normLY);
            std::snprintf(strRX, sizeof(strRX), "X: %+.3f", normRX);
            std::snprintf(strRY, sizeof(strRY), "Y: %+.3f", -normRY);

            std::snprintf(strCircL, sizeof(strCircL), "Circ. Err: %.1f%%", leftMetrics.avgCircularityError);
            std::snprintf(strCircR, sizeof(strCircR), "Circ. Err: %.1f%%", rightMetrics.avgCircularityError);

            auto formatDriftText = [](const StickDriftTracker& d, char* outBuf, size_t bufSz, SDL_Color& outCol) {
                if (d.hasJitterDrift()) {
                    int recDz = d.recommendedDeadzonePct();
                    std::snprintf(outBuf, bufSz, "JITTER: %.1f%% (DZ >= %d%%)", d.jitterPeakPct(), recDz);
                    outCol = (recDz >= 12) ? SDL_Color{255, 95, 95, 255} : SDL_Color{255, 185, 60, 255};
                } else if (!d.isSettled()) {
                    std::snprintf(outBuf, bufSz, "Rest: -- (Moving)");
                    outCol = {150, 160, 180, 255};
                } else {
                    int recDz = d.recommendedDeadzonePct();
                    if (recDz == 0) {
                        std::snprintf(outBuf, bufSz, "Rest: %.1f%% (OK)", d.settledPct());
                        outCol = {90, 235, 150, 255};
                    } else {
                        std::snprintf(outBuf, bufSz, "DRIFT: %.1f%% (DZ >= %d%%)", d.settledPct(), recDz);
                        outCol = (recDz >= 12) ? SDL_Color{255, 95, 95, 255} : SDL_Color{255, 185, 60, 255};
                    }
                }
            };
            formatDriftText(leftDrift, strDriftL, sizeof(strDriftL), colDriftL);
            formatDriftText(rightDrift, strDriftR, sizeof(strDriftR), colDriftR);

            std::snprintf(strGyroSingle, sizeof(strGyroSingle), "G: %+.1f  %+.1f  %+.1f",
                          sixAxisSingle.angular_velocity.x, sixAxisSingle.angular_velocity.y, sixAxisSingle.angular_velocity.z);
            std::snprintf(strAccelSingle, sizeof(strAccelSingle), "A: %+.1f  %+.1f  %+.1f",
                          sixAxisSingle.acceleration.x, sixAxisSingle.acceleration.y, sixAxisSingle.acceleration.z);

            std::snprintf(strGyroDualL, sizeof(strGyroDualL), "G:%+.1f,%+.1f,%+.1f",
                          sixAxisDualL.angular_velocity.x, sixAxisDualL.angular_velocity.y, sixAxisDualL.angular_velocity.z);
            std::snprintf(strAccelDualL, sizeof(strAccelDualL), "A:%+.1f,%+.1f,%+.1f",
                          sixAxisDualL.acceleration.x, sixAxisDualL.acceleration.y, sixAxisDualL.acceleration.z);

            std::snprintf(strGyroDualR, sizeof(strGyroDualR), "G:%+.1f,%+.1f,%+.1f",
                          sixAxisDualR.angular_velocity.x, sixAxisDualR.angular_velocity.y, sixAxisDualR.angular_velocity.z);
            std::snprintf(strAccelDualR, sizeof(strAccelDualR), "A:%+.1f,%+.1f,%+.1f",
                          sixAxisDualR.acceleration.x, sixAxisDualR.acceleration.y, sixAxisDualR.acceleration.z);

            std::snprintf(strSweepSub, sizeof(strSweepSub), "Sweep: %.0fHz", freqR);
        }

        stepBtnAnim(G_ZL,      (kHeld & HidNpadButton_ZL) != 0);
        stepBtnAnim(G_L,       (kHeld & HidNpadButton_L) != 0);
        stepBtnAnim(G_ZR,      (kHeld & HidNpadButton_ZR) != 0);
        stepBtnAnim(G_R,       (kHeld & HidNpadButton_R) != 0);
        stepBtnAnim(G_L_SL,    (kHeld & HidNpadButton_LeftSL) != 0);
        stepBtnAnim(G_L_SR,    (kHeld & HidNpadButton_LeftSR) != 0);
        stepBtnAnim(G_R_SR,    (kHeld & HidNpadButton_RightSR) != 0);
        stepBtnAnim(G_R_SL,    (kHeld & HidNpadButton_RightSL) != 0);
        stepBtnAnim(G_MINUS,   (kHeld & HidNpadButton_Minus) != 0);
        stepBtnAnim(G_PLUS,    (kHeld & HidNpadButton_Plus) != 0);
        stepBtnAnim(G_UP,      (kHeld & HidNpadButton_Up) != 0);
        stepBtnAnim(G_DOWN,    (kHeld & HidNpadButton_Down) != 0);
        stepBtnAnim(G_LEFT,    (kHeld & HidNpadButton_Left) != 0);
        stepBtnAnim(G_RIGHT,   (kHeld & HidNpadButton_Right) != 0);
        stepBtnAnim(G_X,       (kHeld & HidNpadButton_X) != 0);
        stepBtnAnim(G_B,       (kHeld & HidNpadButton_B) != 0);
        stepBtnAnim(G_Y,       (kHeld & HidNpadButton_Y) != 0);
        stepBtnAnim(G_A,       (kHeld & HidNpadButton_A) != 0);
        stepBtnAnim(G_STICK_L, (kHeld & HidNpadButton_StickL) != 0);
        stepBtnAnim(G_STICK_R, (kHeld & HidNpadButton_StickR) != 0);

        // Controller slide-up/down & Wireless Mode "Pop Shake" animations
        float targetLeftCtrl  = showLeftController ? 1.0f : 0.0f;
        float targetRightCtrl = showRightController ? 1.0f : 0.0f;
        float targetLeftRail  = showLeftRail ? 1.0f : 0.0f;
        float targetRightRail = showRightRail ? 1.0f : 0.0f;
        float targetGuide     = showGuide ? 1.0f : 0.0f;

        float leftSpeed  = showLeftController  ? 18.0f : 12.5f;
        float rightSpeed = showRightController ? 18.0f : 12.5f;

        leftCtrlSlide  += (targetLeftCtrl  - leftCtrlSlide)  * expSmoothingFactor(dtSec, leftSpeed);
        rightCtrlSlide += (targetRightCtrl - rightCtrlSlide) * expSmoothingFactor(dtSec, rightSpeed);
        leftRailSlide  += (targetLeftRail  - leftRailSlide)  * expSmoothingFactor(dtSec, 17.0f);
        rightRailSlide += (targetRightRail - rightRailSlide) * expSmoothingFactor(dtSec, 17.0f);
        guideModalAnim += (targetGuide     - guideModalAnim) * expSmoothingFactor(dtSec, 20.0f);

        if (std::fabs(targetLeftCtrl  - leftCtrlSlide)  < 0.004f) leftCtrlSlide  = targetLeftCtrl;
        if (std::fabs(targetRightCtrl - rightCtrlSlide) < 0.004f) rightCtrlSlide = targetRightCtrl;
        if (std::fabs(targetLeftRail  - leftRailSlide)  < 0.004f) leftRailSlide  = targetLeftRail;
        if (std::fabs(targetRightRail - rightRailSlide) < 0.004f) rightRailSlide = targetRightRail;
        if (std::fabs(targetGuide     - guideModalAnim) < 0.004f) guideModalAnim = targetGuide;

        if (leftFlyBoost > 0.0f) {
            leftFlyBoost *= std::exp(-dtSec * 10.0f);
            if (leftFlyBoost < 0.004f) leftFlyBoost = 0.0f;
        }
        if (rightFlyBoost > 0.0f) {
            rightFlyBoost *= std::exp(-dtSec * 10.0f);
            if (rightFlyBoost < 0.004f) rightFlyBoost = 0.0f;
        }

        if (wirelessPopShake > 0.0f) {
            wirelessShakePhase += dtSec * 48.0f;
            wirelessPopShake *= std::exp(-dtSec * 5.8f);
            if (wirelessPopShake < 0.004f) {
                wirelessPopShake = 0.0f;
            }
        }

        // Upward fly-away trajectory when detached while the other Joy-Con stays attached
        float leftHideT  = 1.0f - leftCtrlSlide;
        float rightHideT = 1.0f - rightCtrlSlide;
        int leftOffsetY  = static_cast<int>(std::round(-easeInCubic(leftHideT)  * 760.0f - leftFlyBoost  * 34.0f));
        int rightOffsetY = static_cast<int>(std::round(-easeInCubic(rightHideT) * 760.0f - rightFlyBoost * 34.0f));

        // Wireless Mode Pop-Shake transforms (active ONLY when entering Wireless Mode)
        float popEnvelope = std::sin(std::clamp((1.0f - wirelessPopShake) * 1.45f, 0.0f, 1.0f) * PI) * wirelessPopShake;
        float popScaleL   = (isWirelessJoyConMode && showLeftController)  ? (1.0f + 0.075f * popEnvelope) : 1.0f;
        float popScaleR   = (isWirelessJoyConMode && showRightController) ? (1.0f + 0.075f * popEnvelope) : 1.0f;

        float shakeDamp   = wirelessPopShake * wirelessPopShake;
        int wirelessShakeXL = (isWirelessJoyConMode && showLeftController)
            ? static_cast<int>(std::round(std::sin(wirelessShakePhase) * 13.0f * shakeDamp)) : 0;
        int wirelessShakeYL = (isWirelessJoyConMode && showLeftController)
            ? static_cast<int>(std::round(std::cos(wirelessShakePhase) * 4.5f * shakeDamp)) : 0;
        int wirelessShakeXR = (isWirelessJoyConMode && showRightController)
            ? static_cast<int>(std::round(-std::sin(wirelessShakePhase) * 13.0f * shakeDamp)) : 0;
        int wirelessShakeYR = (isWirelessJoyConMode && showRightController)
            ? static_cast<int>(std::round(std::cos(wirelessShakePhase) * 4.5f * shakeDamp)) : 0;

        // Per-Joy-Con HD Rumble visual vibration transforms
        int rumbleShakeXL = (smoothRumbleL > 0.005f)
            ? static_cast<int>(std::round((std::sin(rumblePhaseL) * 4.4f + std::cos(rumblePhaseL * 2.13f) * 1.4f) * smoothRumbleL)) : 0;
        int rumbleShakeYL = (smoothRumbleL > 0.005f)
            ? static_cast<int>(std::round(std::cos(rumblePhaseL * 1.37f) * 2.6f * smoothRumbleL)) : 0;
        float rumbleScaleL = (smoothRumbleL > 0.005f)
            ? (1.0f + 0.012f * std::sin(rumblePhaseL * 0.5f) * smoothRumbleL) : 1.0f;
        float rumbleGlowL = (smoothRumbleL > 0.005f)
            ? std::clamp(smoothRumbleL * (0.50f + 0.16f * std::sin(rumblePhaseL * 0.5f)), 0.0f, 1.0f) : 0.0f;

        int rumbleShakeXR = (smoothRumbleR > 0.005f)
            ? static_cast<int>(std::round((std::sin(rumblePhaseR + 1.1f) * 4.4f + std::cos(rumblePhaseR * 2.13f + 0.7f) * 1.4f) * smoothRumbleR)) : 0;
        int rumbleShakeYR = (smoothRumbleR > 0.005f)
            ? static_cast<int>(std::round(std::cos(rumblePhaseR * 1.37f + 0.9f) * 2.6f * smoothRumbleR)) : 0;
        float rumbleScaleR = (smoothRumbleR > 0.005f)
            ? (1.0f + 0.012f * std::sin(rumblePhaseR * 0.5f + 1.1f) * smoothRumbleR) : 1.0f;
        float rumbleGlowR = (smoothRumbleR > 0.005f)
            ? std::clamp(smoothRumbleR * (0.50f + 0.16f * std::sin(rumblePhaseR * 0.5f + 1.1f)), 0.0f, 1.0f) : 0.0f;

        int totalShakeXL = wirelessShakeXL + rumbleShakeXL;
        int totalShakeYL = wirelessShakeYL + rumbleShakeYL;
        float totalScaleL = popScaleL * rumbleScaleL;

        int totalShakeXR = wirelessShakeXR + rumbleShakeXR;
        int totalShakeYR = wirelessShakeYR + rumbleShakeYR;
        float totalScaleR = popScaleR * rumbleScaleR;

        float syncGlowBoost = isWirelessJoyConMode ? (wirelessPopShake * 0.42f) : 0.0f;

        SDL_SetRenderDrawColor(renderer, 18, 20, 27, 255);
        SDL_RenderClear(renderer);

        if (customBg) {
            SDL_RenderCopy(renderer, customBg, nullptr, nullptr);
        }

        SDL_Color leftRing       = scaleColor(leftMainColor, 1.0f, 105);
        SDL_Color rightRing      = scaleColor(rightMainColor, 1.0f, 105);
        SDL_Color leftGlowColor  = makeJoyConGlowColor(leftMainColor);
        SDL_Color rightGlowColor = makeJoyConGlowColor(rightMainColor);

        // =========================================================================
        // LEFT CONTROLLER (base x=54..294, w=240, cx=174, cy=390 | Outer margin 16px)
        // =========================================================================
        if (leftCtrlSlide > 0.01f) {
            constexpr int pivotLX = 174;
            int pivotLY = 390 + leftOffsetY + totalShakeYL;

            auto mapRectL = [&](int x, int y, int w, int h) -> SDL_Rect {
                int bx = x + totalShakeXL;
                int by = y + leftOffsetY + totalShakeYL;
                if (std::fabs(totalScaleL - 1.0f) < 0.001f) {
                    return SDL_Rect{bx, by, w, h};
                }
                int sx = pivotLX + static_cast<int>(std::round((bx - pivotLX) * totalScaleL));
                int sy = pivotLY + static_cast<int>(std::round((by - pivotLY) * totalScaleL));
                int sw = std::max(2, static_cast<int>(std::round(w * totalScaleL)));
                int sh = std::max(2, static_cast<int>(std::round(h * totalScaleL)));
                return SDL_Rect{sx, sy, sw, sh};
            };

            auto mapPtL = [&](int x, int y) -> SDL_Point {
                int bx = x + totalShakeXL;
                int by = y + leftOffsetY + totalShakeYL;
                if (std::fabs(totalScaleL - 1.0f) < 0.001f) {
                    return SDL_Point{bx, by};
                }
                return SDL_Point{
                    pivotLX + static_cast<int>(std::round((bx - pivotLX) * totalScaleL)),
                    pivotLY + static_cast<int>(std::round((by - pivotLY) * totalScaleL))
                };
            };

            SDL_Rect leftShellRect = mapRectL(54, 130, 240, 520);

            if (leftRailSlide > 0.01f) {
                float rEase = easeOutCubic(leftRailSlide);
                int baseRailX = static_cast<int>(std::round(252.0f + rEase * 54.0f));
                SDL_Point railPt = mapPtL(baseRailX, 270);
                drawRailStrip(renderer, textRenderer, glowCache, btnRailLBaseTex, btnRailLGlyphTex, glowRailLTex,
                              railPt.x, railPt.y, "SL", "SR",
                              std::max(btnGlow[G_L_SL], syncGlowBoost), std::max(btnGlow[G_L_SR], syncGlowBoost),
                              btnPress[G_L_SL], btnPress[G_L_SR],
                              leftMainColor, leftGlowColor);
            }

            SDL_Rect zlRect = mapRectL(67, 53, 215, 32);
            SDL_Rect lRect  = mapRectL(67, 90, 215, 32);
            drawModularButtonRect(renderer, textRenderer, glowCache, btnZLBaseTex, btnZLGlyphTex, glowZLTex, "ZL",
                                  zlRect.x, zlRect.y, zlRect.w, zlRect.h, btnGlow[G_ZL], btnPress[G_ZL], leftSubColor, leftGlowColor);
            drawModularButtonRect(renderer, textRenderer, glowCache, btnLBaseTex,  btnLGlyphTex,  glowLTex,  "L",
                                  lRect.x, lRect.y, lRect.w, lRect.h, btnGlow[G_L], btnPress[G_L], leftSubColor, leftGlowColor);

            if (rumbleGlowL > 0.01f) {
                glowCache.drawBoxGlow(leftShellRect.x + 14, leftShellRect.y + 18,
                                      leftShellRect.w - 28, leftShellRect.h - 36,
                                      rumbleGlowL, leftGlowColor);
            }

            if (shellLeftTex) {
                SDL_SetTextureColorMod(shellLeftTex, leftMainColor.r, leftMainColor.g, leftMainColor.b);
                SDL_RenderCopy(renderer, shellLeftTex, nullptr, &leftShellRect);
            } else {
                drawJoyConShellFallback(renderer, leftShellRect.x, leftShellRect.y, leftShellRect.w, leftShellRect.h, leftMainColor);
            }

            SDL_Rect minusRect = mapRectL(237, 160, 32, 12);
            drawModularButtonRect(renderer, textRenderer, glowCache, nullptr, nullptr, nullptr, nullptr,
                                  minusRect.x, minusRect.y, minusRect.w, minusRect.h, btnGlow[G_MINUS], btnPress[G_MINUS], leftSubColor, leftGlowColor);

            int btnRL = std::max(14, static_cast<int>(std::round(23.0f * totalScaleL)));
            SDL_Point pUp    = mapPtL(174, 445);
            SDL_Point pDown  = mapPtL(174, 545);
            SDL_Point pLeft  = mapPtL(124, 495);
            SDL_Point pRight = mapPtL(224, 495);
            drawModularButtonCircle(renderer, circleCache, glowCache, btnCircleTex, pUp.x,    pUp.y,    btnRL, btnGlow[G_UP],    btnPress[G_UP],    leftSubColor, leftGlowColor);
            drawModularButtonCircle(renderer, circleCache, glowCache, btnCircleTex, pDown.x,  pDown.y,  btnRL, btnGlow[G_DOWN],  btnPress[G_DOWN],  leftSubColor, leftGlowColor);
            drawModularButtonCircle(renderer, circleCache, glowCache, btnCircleTex, pLeft.x,  pLeft.y,  btnRL, btnGlow[G_LEFT],  btnPress[G_LEFT],  leftSubColor, leftGlowColor);
            drawModularButtonCircle(renderer, circleCache, glowCache, btnCircleTex, pRight.x, pRight.y, btnRL, btnGlow[G_RIGHT], btnPress[G_RIGHT], leftSubColor, leftGlowColor);

            SDL_Point pStickL = mapPtL(174, 258);
            int stickRL = std::max(36, static_cast<int>(std::round(58.0f * totalScaleL)));
            drawStickVisualizer(renderer, textRenderer, circleCache, glowCache, stickCapTex,
                                pStickL.x, pStickL.y, stickRL, normLX, normLY,
                                std::max(btnGlow[G_STICK_L], syncGlowBoost * 0.7f), btnPress[G_STICK_L], true,
                                leftMainColor, leftGlowColor, strLX, strLY, nullptr, nullptr, muted,
                                nullptr, &leftDrift, nullptr, &leftTrail);

            if (glyphsLeftTex) {
                SDL_RenderCopy(renderer, glyphsLeftTex, nullptr, &leftShellRect);
            }
            if (overlayLeftTex) {
                SDL_RenderCopy(renderer, overlayLeftTex, nullptr, &leftShellRect);
            }

            if (hasLeftColor) {
                SDL_Point badgePtL = mapPtL(16, 324);
                drawVerticalColorBadge(renderer, textRenderer, badgePtL.x, badgePtL.y, true, leftMainColor);
            }
        }

        // =========================================================================
        // RIGHT CONTROLLER (base x=986..1226, w=240, cx=1106, cy=390 | Outer margin 16px)
        // =========================================================================
        if (rightCtrlSlide > 0.01f) {
            constexpr int pivotRX = 1106;
            int pivotRY = 390 + rightOffsetY + totalShakeYR;

            auto mapRectR = [&](int x, int y, int w, int h) -> SDL_Rect {
                int bx = x + totalShakeXR;
                int by = y + rightOffsetY + totalShakeYR;
                if (std::fabs(totalScaleR - 1.0f) < 0.001f) {
                    return SDL_Rect{bx, by, w, h};
                }
                int sx = pivotRX + static_cast<int>(std::round((bx - pivotRX) * totalScaleR));
                int sy = pivotRY + static_cast<int>(std::round((by - pivotRY) * totalScaleR));
                int sw = std::max(2, static_cast<int>(std::round(w * totalScaleR)));
                int sh = std::max(2, static_cast<int>(std::round(h * totalScaleR)));
                return SDL_Rect{sx, sy, sw, sh};
            };

            auto mapPtR = [&](int x, int y) -> SDL_Point {
                int bx = x + totalShakeXR;
                int by = y + rightOffsetY + totalShakeYR;
                if (std::fabs(totalScaleR - 1.0f) < 0.001f) {
                    return SDL_Point{bx, by};
                }
                return SDL_Point{
                    pivotRX + static_cast<int>(std::round((bx - pivotRX) * totalScaleR)),
                    pivotRY + static_cast<int>(std::round((by - pivotRY) * totalScaleR))
                };
            };

            SDL_Rect rightShellRect = mapRectR(986, 130, 240, 520);

            if (rightRailSlide > 0.01f) {
                float rEase = easeOutCubic(rightRailSlide);
                int baseRailX = static_cast<int>(std::round(986.0f - rEase * 54.0f));
                SDL_Point railPt = mapPtR(baseRailX, 270);
                drawRailStrip(renderer, textRenderer, glowCache, btnRailRBaseTex, btnRailRGlyphTex, glowRailRTex,
                              railPt.x, railPt.y, "SR", "SL",
                              std::max(btnGlow[G_R_SR], syncGlowBoost), std::max(btnGlow[G_R_SL], syncGlowBoost),
                              btnPress[G_R_SR], btnPress[G_R_SL],
                              rightMainColor, rightGlowColor);
            }

            SDL_Rect zrRect = mapRectR(998, 53, 215, 32);
            SDL_Rect rRect  = mapRectR(998, 90, 215, 32);
            drawModularButtonRect(renderer, textRenderer, glowCache, btnZRBaseTex, btnZRGlyphTex, glowZRTex, "ZR",
                                  zrRect.x, zrRect.y, zrRect.w, zrRect.h, btnGlow[G_ZR], btnPress[G_ZR], rightSubColor, rightGlowColor);
            drawModularButtonRect(renderer, textRenderer, glowCache, btnRBaseTex,  btnRGlyphTex,  glowRTex,  "R",
                                  rRect.x, rRect.y, rRect.w, rRect.h, btnGlow[G_R], btnPress[G_R], rightSubColor, rightGlowColor);

            if (rumbleGlowR > 0.01f) {
                glowCache.drawBoxGlow(rightShellRect.x + 14, rightShellRect.y + 18,
                                      rightShellRect.w - 28, rightShellRect.h - 36,
                                      rumbleGlowR, rightGlowColor);
            }

            if (shellRightTex) {
                SDL_SetTextureColorMod(shellRightTex, rightMainColor.r, rightMainColor.g, rightMainColor.b);
                SDL_RenderCopy(renderer, shellRightTex, nullptr, &rightShellRect);
            } else {
                drawJoyConShellFallback(renderer, rightShellRect.x, rightShellRect.y, rightShellRect.w, rightShellRect.h, rightMainColor);
            }

            SDL_Point plusCenter = mapPtR(1027, 166);
            if (btnGlow[G_PLUS] > 0.01f) {
                glowCache.drawCircleGlow(plusCenter.x, plusCenter.y, 20, btnGlow[G_PLUS], rightGlowColor);
            }
            SDL_Rect plusH = mapRectR(1011, 160, 32, 12);
            SDL_Rect plusV = mapRectR(1021, 150, 12, 32);
            drawModularButtonRect(renderer, textRenderer, glowCache, nullptr, nullptr, nullptr, nullptr,
                                  plusH.x, plusH.y, plusH.w, plusH.h, btnGlow[G_PLUS], btnPress[G_PLUS], rightSubColor, rightGlowColor, false);
            drawModularButtonRect(renderer, textRenderer, glowCache, nullptr, nullptr, nullptr, nullptr,
                                  plusV.x, plusV.y, plusV.w, plusV.h, btnGlow[G_PLUS], btnPress[G_PLUS], rightSubColor, rightGlowColor, false);

            int btnRR = std::max(14, static_cast<int>(std::round(23.0f * totalScaleR)));
            SDL_Point pX = mapPtR(1106, 215);
            SDL_Point pB = mapPtR(1106, 315);
            SDL_Point pY = mapPtR(1056, 265);
            SDL_Point pA = mapPtR(1156, 265);
            drawModularButtonCircle(renderer, circleCache, glowCache, btnCircleTex, pX.x, pX.y, btnRR, btnGlow[G_X], btnPress[G_X], rightSubColor, rightGlowColor);
            drawModularButtonCircle(renderer, circleCache, glowCache, btnCircleTex, pB.x, pB.y, btnRR, btnGlow[G_B], btnPress[G_B], rightSubColor, rightGlowColor);
            drawModularButtonCircle(renderer, circleCache, glowCache, btnCircleTex, pY.x, pY.y, btnRR, btnGlow[G_Y], btnPress[G_Y], rightSubColor, rightGlowColor);
            drawModularButtonCircle(renderer, circleCache, glowCache, btnCircleTex, pA.x, pA.y, btnRR, btnGlow[G_A], btnPress[G_A], rightSubColor, rightGlowColor);

            SDL_Point pStickR = mapPtR(1106, 455);
            int stickRR = std::max(36, static_cast<int>(std::round(58.0f * totalScaleR)));
            drawStickVisualizer(renderer, textRenderer, circleCache, glowCache, stickCapTex,
                                pStickR.x, pStickR.y, stickRR, normRX, normRY,
                                std::max(btnGlow[G_STICK_R], syncGlowBoost * 0.7f), btnPress[G_STICK_R], true,
                                rightMainColor, rightGlowColor, strRX, strRY, nullptr, nullptr, muted,
                                nullptr, &rightDrift, nullptr, &rightTrail);

            if (glyphsRightTex) {
                SDL_RenderCopy(renderer, glyphsRightTex, nullptr, &rightShellRect);
            }
            if (overlayRightTex) {
                SDL_RenderCopy(renderer, overlayRightTex, nullptr, &rightShellRect);
            }

            if (hasRightColor) {
                SDL_Point badgePtR = mapPtR(1236, 324);
                drawVerticalColorBadge(renderer, textRenderer, badgePtR.x, badgePtR.y, false, rightMainColor);
            }
        }

        // =========================================================================
        // CARD 1: TOP TELEMETRY CARD (x=364..916, y=32..146, w=552, h=114)
        // =========================================================================
        SDL_Rect topCard = {364, 32, 552, 114};
        SDL_SetRenderDrawColor(renderer, 23, 26, 35, 255);
        SDL_RenderFillRect(renderer, &topCard);
        SDL_SetRenderDrawColor(renderer, 55, 62, 78, 255);
        SDL_RenderDrawRect(renderer, &topCard);

        // Row 1: Battery L & R (y=44)
        if (isFullKey) {
            drawBatteryIndicator(renderer, textRenderer, 380, 44, "BAT:", validPwrL, pwrL, leftMainColor);
        } else {
            drawBatteryIndicator(renderer, textRenderer, 380, 44, "L:", validPwrL, pwrL, leftMainColor);
            drawBatteryIndicator(renderer, textRenderer, 648, 44, "R:", validPwrR, pwrR, rightMainColor);
        }

        // Divider
        SDL_SetRenderDrawColor(renderer, 55, 62, 78, 255);
        SDL_RenderDrawLine(renderer, 380, 72, 900, 72);

        // Row 2: Polling Rate + NFC Box (y=81)
        int hz = pollingMonitor.hz();
        char hzStr[32];
        const char* stabLabel = "IDLE";
        SDL_Color stabCol = muted;
        if (hz > 0) {
            std::snprintf(hzStr, sizeof(hzStr), "Polling: %d Hz", hz);
            if (hz >= 55) {
                stabLabel = "STABLE";
                stabCol = {80, 235, 145, 255};
            } else if (hz >= 30) {
                stabLabel = "FAIR";
                stabCol = {255, 185, 60, 255};
            } else {
                stabLabel = "LAG";
                stabCol = {255, 85, 95, 255};
            }
        } else {
            std::snprintf(hzStr, sizeof(hzStr), "Polling: -- Hz");
        }
        textRenderer.drawLeft(true, hzStr, 380, 86, white);
        textRenderer.drawLeft(true, stabLabel, 516, 86, stabCol);

        SDL_Rect nfcBox = {648, 81, 252, 24};
        SDL_Color nfcBg = {28, 32, 44, 255};
        SDL_Color nfcBorder = {72, 82, 105, 255};
        SDL_Color nfcTextCol = white;
        if (nfcScanner.isScanning()) {
            float nfcPulse = 0.5f + 0.5f * std::sin(elapsedSec * 6.0f);
            nfcBg = lerpColor({24, 38, 52, 255}, {36, 62, 84, 255}, nfcPulse);
            nfcBorder = lerpColor({60, 175, 225, 255}, {150, 240, 255, 255}, nfcPulse);
            nfcTextCol = {130, 232, 255, 255};
        } else if (nfcScanner.isTagDetected()) {
            nfcBg = {24, 52, 38, 255};
            nfcBorder = {75, 230, 140, 255};
            nfcTextCol = {95, 245, 160, 255};
        }
        SDL_SetRenderDrawColor(renderer, nfcBg.r, nfcBg.g, nfcBg.b, 255);
        SDL_RenderFillRect(renderer, &nfcBox);
        SDL_SetRenderDrawColor(renderer, nfcBorder.r, nfcBorder.g, nfcBorder.b, 255);
        SDL_RenderDrawRect(renderer, &nfcBox);
        textRenderer.drawCentered(true, nfcScanner.statusText(), 774, 86, nfcTextCol);

        // Divider
        SDL_SetRenderDrawColor(renderer, 55, 62, 78, 255);
        SDL_RenderDrawLine(renderer, 380, 114, 900, 114);

        // Row 3: NFC Hint (y=123)
        textRenderer.drawCentered(true, "NFC Test: Tap [NFC] box or Hold [L3 + R3] (0.8s)", 640, 123, muted);

        // =========================================================================
        // CARD 2: MAIN DIAGNOSTIC CARD (x=364..916, y=160..688, w=552, h=528)
        // =========================================================================
        SDL_Rect centerPanel = {364, 160, 552, 528};
        SDL_SetRenderDrawColor(renderer, 23, 26, 35, 255);
        SDL_RenderFillRect(renderer, &centerPanel);
        SDL_SetRenderDrawColor(renderer, 55, 62, 78, 255);
        SDL_RenderDrawRect(renderer, &centerPanel);

        // Section 1: Mode Title (y=172)
        char modeLabel[64];
        if (leftAttachedOnly) {
            std::snprintf(modeLabel, sizeof(modeLabel), "Mode: Handheld (Left Joy-Con Attached)");
        } else if (rightAttachedOnly) {
            std::snprintf(modeLabel, sizeof(modeLabel), "Mode: Handheld (Right Joy-Con Attached)");
        } else if (isFullKey) {
            std::snprintf(modeLabel, sizeof(modeLabel), "Mode: Pro Controller / Gamepad (P%d)", activeFullSlot + 1);
        } else if (isDualDetached) {
            std::snprintf(modeLabel, sizeof(modeLabel), "Mode: Wireless Dual Joy-Con (P%d)", activeDualSlot + 1);
        } else if (hasSplitPair) {
            std::snprintf(modeLabel, sizeof(modeLabel), "Mode: Wireless Dual Joy-Con (P%d + P%d)", splitLeftSlot + 1, splitRightSlot + 1);
        } else if (isHandheld) {
            std::snprintf(modeLabel, sizeof(modeLabel), "Mode: Handheld Joy-Con");
        } else if (singleLeft) {
            std::snprintf(modeLabel, sizeof(modeLabel), "Mode: Wireless Joy-Con L (P%d)", singleSlot + 1);
        } else if (singleRight) {
            std::snprintf(modeLabel, sizeof(modeLabel), "Mode: Wireless Joy-Con R (P%d)", singleSlot + 1);
        } else {
            std::snprintf(modeLabel, sizeof(modeLabel), "Mode: Searching Controller...");
        }
        textRenderer.drawCentered(false, modeLabel, 640, 172, white);

        // Divider
        SDL_SetRenderDrawColor(renderer, 55, 62, 78, 255);
        SDL_RenderDrawLine(renderer, 380, 200, 900, 200);

        // Section 2: Analog Sticks (y=212..412, Left cx=502, Right cx=778)
        SDL_RenderDrawLine(renderer, 640, 212, 640, 412);
        textRenderer.drawCentered(true, "LEFT STICK", 502, 212, leftRing);
        textRenderer.drawCentered(true, "RIGHT STICK", 778, 212, rightRing);
        drawStickVisualizer(renderer, textRenderer, circleCache, glowCache, nullptr,
                            502, 276, 48, normLX, normLY, btnGlow[G_STICK_L], btnPress[G_STICK_L], false,
                            leftMainColor, leftGlowColor, nullptr, nullptr, strCircL, strDriftL, colDriftL,
                            &leftMetrics, &leftDrift, &leftTravel, &leftTrail);
        drawStickVisualizer(renderer, textRenderer, circleCache, glowCache, nullptr,
                            778, 276, 48, normRX, normRY, btnGlow[G_STICK_R], btnPress[G_STICK_R], false,
                            rightMainColor, rightGlowColor, nullptr, nullptr, strCircR, strDriftR, colDriftR,
                            &rightMetrics, &rightDrift, &rightTravel, &rightTrail);

        // Divider
        SDL_SetRenderDrawColor(renderer, 55, 62, 78, 255);
        SDL_RenderDrawLine(renderer, 380, 422, 900, 422);

        // Section 3: Gyro/Accel (x=380..726, cx=553) & HD Rumble (x=726..900, cx=813)
        SDL_RenderDrawLine(renderer, 726, 434, 726, 558);

        if (showDualGyroBoxes) {
            textRenderer.drawCentered(false, "GYRO / ACCEL (L & R)", 553, 434, white);
            drawGyroBox(renderer, textRenderer, circleCache, 468, 456, 124, 52, "LEFT", strGyroDualL, strAccelDualL, leftMainColor, sixAxisDualL);
            drawGyroBox(renderer, textRenderer, circleCache, 638, 456, 124, 52, "RIGHT", strGyroDualR, strAccelDualR, rightMainColor, sixAxisDualR);
        } else {
            SDL_Color singleGyroCol = (!showLeftController && showRightController) ? rightMainColor : leftMainColor;
            textRenderer.drawCentered(false, "GYRO / ACCEL", 553, 434, white);
            drawGyroBox(renderer, textRenderer, circleCache, 553, 456, 210, 64, nullptr, strGyroSingle, strAccelSingle, singleGyroCol, sixAxisSingle);
        }

        drawRumblePanel(renderer, textRenderer, 813, 434, rumbleMode, smoothRumbleL, smoothRumbleR, strSweepSub, leftMainColor, rightMainColor);

        // Divider
        SDL_SetRenderDrawColor(renderer, 55, 62, 78, 255);
        SDL_RenderDrawLine(renderer, 380, 568, 900, 568);

        // Section 4: Recent Inputs & Chattering (x=380..900, w=520)
        drawInputHistoryPanel(renderer, textRenderer, 380, 580, 520, inputHistory);

        // Divider
        SDL_SetRenderDrawColor(renderer, 55, 62, 78, 255);
        SDL_RenderDrawLine(renderer, 380, 644, 900, 644);

        // Section 5: Footer Shortcuts / Hold Progress (y=656..676)
        float activeHoldRatio = 0.0f;
        const char* activeHoldLabel = nullptr;
        SDL_Color activeHoldColor = leftGlowColor;

        if (holdExitMs > 20.0f) {
            activeHoldRatio = std::clamp(holdExitMs / HOLD_EXIT_MS, 0.0f, 1.0f);
            activeHoldLabel = singleJoyExitCombo
                ? "HOLDING [SL+SR+STICK] : EXITING TO HOMEBREW MENU..."
                : "HOLDING [+ & -] : EXITING TO HOMEBREW MENU...";
            activeHoldColor = {255, 85, 95, 255};
        } else if (holdGuideMs > 20.0f && !guideTriggered) {
            activeHoldRatio = std::clamp(holdGuideMs / HOLD_ACTION_MS, 0.0f, 1.0f);
            activeHoldLabel = showGuide ? "HOLDING [L+R] : CLOSING GUIDE..." : "HOLDING [L+R] : OPENING GUIDE...";
            activeHoldColor = {90, 220, 255, 255};
        } else if (holdNfcMs > 20.0f && !nfcTriggered) {
            activeHoldRatio = std::clamp(holdNfcMs / HOLD_ACTION_MS, 0.0f, 1.0f);
            activeHoldLabel = nfcScanner.isScanning() ? "HOLDING [L3+R3] : STOPPING NFC SCAN..." : "HOLDING [L3+R3] : STARTING NFC SCAN...";
            activeHoldColor = {110, 225, 255, 255};
        } else if (holdMinusMs > 20.0f && !minusTriggered) {
            activeHoldRatio = std::clamp(holdMinusMs / HOLD_ACTION_MS, 0.0f, 1.0f);
            activeHoldLabel = "HOLDING [-] : RESETTING DIAGNOSTIC STATS...";
            activeHoldColor = leftGlowColor;
        } else if (holdPlusMs > 20.0f && !plusTriggered) {
            activeHoldRatio = std::clamp(holdPlusMs / HOLD_ACTION_MS, 0.0f, 1.0f);
            activeHoldLabel = "HOLDING [+] : SWITCHING RUMBLE MODE...";
            activeHoldColor = rightGlowColor;
        }

        if (activeHoldLabel != nullptr) {
            textRenderer.drawCentered(true, activeHoldLabel, 640, 650, activeHoldColor);
            SDL_Rect barBg = {420, 668, 440, 8};
            SDL_SetRenderDrawColor(renderer, 34, 39, 52, 255);
            SDL_RenderFillRect(renderer, &barBg);

            int fillW = static_cast<int>(440.0f * activeHoldRatio);
            if (fillW > 0) {
                SDL_Rect barFill = {420, 668, fillW, 8};
                SDL_SetRenderDrawColor(renderer, activeHoldColor.r, activeHoldColor.g, activeHoldColor.b, 255);
                SDL_RenderFillRect(renderer, &barFill);
            }
        } else if (showSecretWatermark) {
            textRenderer.drawCentered(true, "JOYCON TESTER 3000  •  ORIGINAL ENGINE BY SEIYA (2026)", 640, 657, {90, 235, 150, 255});
        } else if (singleLeft || singleRight) {
            textRenderer.drawCentered(true, "Single Joy-Con: Hold [SL+SR] Guide   •   Hold [SL+SR+Stick] Exit", 640, 657, muted);
        } else {
            textRenderer.drawCentered(true, "Hold [-] Reset   •   Hold [+] Rumble   •   [L+R] Guide   •   [+ & -] Exit", 640, 657, muted);
        }

        if (guideModalAnim > 0.005f) {
            drawGuideModal(renderer, textRenderer, guideModalAnim);
        }

        if (touchActive) {
            for (s32 i = 0; i < touchState.count; i++) {
                circleCache.drawOutline(touchState.touches[i].x, touchState.touches[i].y, 28, {255, 220, 80, 255});
            }
        }

        SDL_RenderPresent(renderer);
    }

    nfcScanner.shutdown();
    stopAllVibration(vibHandheld, vibDual, vibFull, vibLeft, vibRight);

    if (hasGyroHandheld) hidStopSixAxisSensor(gyroHandheld[0]);
    for (int i = 0; i < MAX_EXT_SLOTS; i++) {
        if (hasGyroDual[i]) {
            hidStopSixAxisSensor(gyroDual[i][0]);
            hidStopSixAxisSensor(gyroDual[i][1]);
        }
        if (hasGyroFull[i])  hidStopSixAxisSensor(gyroFull[i][0]);
        if (hasGyroLeft[i])  hidStopSixAxisSensor(gyroLeft[i][0]);
        if (hasGyroRight[i]) hidStopSixAxisSensor(gyroRight[i][0]);
    }

    textRenderer.clear();
    circleCache.clear();
    glowCache.clear();

    SDL_Texture* textures[] = {
        customBg, shellLeftTex, shellRightTex, glyphsLeftTex, glyphsRightTex,
        overlayLeftTex, overlayRightTex, btnCircleTex, stickCapTex,
        btnZLBaseTex, btnZLGlyphTex, btnLBaseTex, btnLGlyphTex,
        btnZRBaseTex, btnZRGlyphTex, btnRBaseTex, btnRGlyphTex,
        btnRailLBaseTex, btnRailLGlyphTex, btnRailRBaseTex, btnRailRGlyphTex,
        glowZLTex, glowLTex, glowZRTex, glowRTex, glowRailLTex, glowRailRTex
    };
    for (SDL_Texture* tex : textures) {
        if (tex) SDL_DestroyTexture(tex);
    }

    if (fontSmall) TTF_CloseFont(fontSmall);
    if (font) TTF_CloseFont(font);
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    TTF_Quit();
    IMG_Quit();
    SDL_Quit();
    romfsExit();
    return 0;
}
