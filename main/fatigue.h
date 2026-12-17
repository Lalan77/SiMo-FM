// fatigue.h - Indicador EXPERIMENTAL 0-100 y niveles con histeresis
#pragma once
#include "shared.h"

struct FatigueEvent { bool entered_high; bool entered_extreme; bool recovered; };
struct FatigueRefs  { bool ready; float rms0_mv, mdf0_hz, sd0_deg, v0_dps, cv0; };

void         fatigue_reset(ExMode mode);
void         fatigue_on_rep(const ImuFeatures &imu, int64_t t_us);
FatigueEvent fatigue_update(const EmgFeatures &emg, const ImuFeatures &imu, int64_t t_us, FatigueOut *out);
FatigueRefs  fatigue_refs();
