#pragma once

#include "axis.hpp"
// Keep assertions (including calls under test) live in both translation units.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>

inline struct ODrive {
    size_t encoder_axis_count_ = 1;
    struct { uint32_t reset_flags, software_reset_reason; } system_stats_;
    enum class ResetReason { can };
    static void reset_with_reason(ResetReason) { assert(false); }
    void clear_errors() { assert(false); }
} odrv;

inline uint32_t now_ms;
inline uint32_t HAL_GetTick() { return now_ms; }
inline float vbus_voltage, ibus_;
constexpr int CAN1_SCE_IRQn = 0, GPIO_COUNT = 1;
inline bool NVIC_GetEnableIRQ(int) { return false; }
inline void NVIC_SetPendingIRQ(int) {}
inline void __DMB() {}
inline int get_gpio(int pin) { return pin; }
inline float get_adc_voltage(int) { return 0; }

inline unsigned critical_depth;
struct CriticalSection {
    CriticalSection() { ++critical_depth; }
    ~CriticalSection() { --critical_depth; }
    explicit operator bool() const { return true; }
};
#define CRITICAL_SECTION() if (CriticalSection in_critical{})
#define MEASURE_TIME(timer) if (true)
