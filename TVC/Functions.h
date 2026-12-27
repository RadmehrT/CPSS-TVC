#ifndef Functions_h
#define Functions_h

#include "Arduino.h"


namespace ParametricFunctions {

    //functions.inl
    inline float goToZero(float t) {
        return 0.0f;
    }

    inline float goToSeven(float t) {
        return 7.0f;
    }

    inline float goToNegativeSeven(float t) {
        return -7.0f;
    }

    inline float goToFifteen(float t) {
      return 15.0f;
    }

    inline float circleX(float t) {
        const float CYCLE_SECONDS = 10.0;  // One full sine-wave rotation
        const float pitchAmplitude = 7.0; // Amplitude of the pitch motion
        
        float phase = 2.0f * PI * (t / 1000.0f) / CYCLE_SECONDS;
        return pitchAmplitude * cos(phase);
    }

    inline float circleY(float t) {
        const float CYCLE_SECONDS = 10.0;  // One full sine-wave rotation
        const float yawAmplitude = 7.0; // Amplitude of the yaw motion

        float phase = 2.0f * PI * (t / 1000.0f) / CYCLE_SECONDS;
        return yawAmplitude * sin(phase);
    }
}  
#endif
