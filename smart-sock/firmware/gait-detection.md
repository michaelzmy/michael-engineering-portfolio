# Smart Sock gait detection

These two excerpts come from `Position_GaitUpdate` in [`Position.cpp`](lib/Position/Position.cpp). The first labels each moment of a step from insole pressure; the second turns successive heel strikes into a running estimate of stride time.

## Classify foot contact

Each insole reports 18 pressure readings. The firmware sums the four points under the heel and the eight under the forefoot and toes, and also tracks the total load across all 18. The six midfoot points count toward the total but not toward either group.

`HEEL_THRESHOLD` and `FOREFOOT_THRESHOLD` are both set to 30, and a total below 20 counts as swing.

```cpp
uint32_t heelSum = sumHeel(s_footPoints);
uint32_t foreSum = sumForefoot(s_footPoints);

if (s_footTotal < 20) {
    newPhase = GAIT_SWING;
} else if (heelSum >= HEEL_THRESHOLD && foreSum < FOREFOOT_THRESHOLD) {
    newPhase = GAIT_HEEL_STRIKE;
} else if (heelSum >= HEEL_THRESHOLD && foreSum >= FOREFOOT_THRESHOLD) {
    newPhase = GAIT_STANCE;
} else if (heelSum < HEEL_THRESHOLD && foreSum >= FOREFOOT_THRESHOLD) {
    newPhase = GAIT_PUSH_OFF;
} else {
    newPhase = GAIT_SWING;
}
```

The rules follow a typical step: the heel loads first, then the whole foot, then the forefoot alone as the foot pushes off. Two cases fall outside that pattern. A foot that lands flat loads heel and forefoot together, so it moves straight to stance and never registers a heel strike. A foot bearing weight mainly on the midfoot reaches the final `else` and is labelled swing. Flat-footed, shuffling steps are common in Parkinsonian gait, so the first case matters for the people this project is meant to help.

## Estimate stride timing

The firmware records the moment each heel strike begins. The interval between two heel strikes of the same foot is a stride (gait research reserves “step” for heel strike to opposite heel strike, although the variable below is named `s_stepPeriodMs`). Intervals shorter than 0.3 s or longer than 3 s are discarded as implausible. Each accepted interval contributes a quarter of the updated estimate. Between heel strikes, elapsed time divided by that estimate gives the foot’s position in its cycle, from 0 to 1.

```cpp
if (newPhase == GAIT_HEEL_STRIKE && oldPhase != GAIT_HEEL_STRIKE) {
    if (s_lastHeelStrike != 0) {
        uint32_t period = now - s_lastHeelStrike;
        if (period >= 300 && period <= 3000) {
            s_stepPeriodMs = (s_stepPeriodMs * 3 + period) / 4;
        }
    }
    s_lastHeelStrike = now;
    s_continuousPhase = 0.0f;
} else if (s_lastHeelStrike != 0) {
    s_continuousPhase = fmodf((float)(now - s_lastHeelStrike) / s_stepPeriodMs, 1.0f);
}
```

Because `fmodf` wraps the result back to zero, the cycle position keeps advancing even when no heel strike arrives. If the wearer freezes, this value alone would continue as though they were still walking. Two other parts of the routine guard against that. A freeze flag is raised when the gyroscope shows almost no leg rotation for a second, and the phase confidence, otherwise fixed at 0.9 once a heel strike has been seen, is halved while that flag is up. The closed-loop cue in `main.cpp` requires a confidence of at least 0.7, so it stays silent during a detected freeze.

[Back to Smart Sock](../README.md)
