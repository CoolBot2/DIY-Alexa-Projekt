/*
 * adaptive_threshold.h
 *
 *  Created on: Jan 20, 2026
 *      Author: nunu
 */

#ifndef SRC_ADAPTIVE_THRESHOLD_H_
#define SRC_ADAPTIVE_THRESHOLD_H_

#include <stdint.h>
#include <math.h>

class AdaptiveThreshold {
private:
    // Configuration: how fast the system adapts to new noise levels (0.001 = very slow, 0.1 = fast)
    float noise_learning_rate_;

    // Target Signal-to-Noise Ratio (SNR) in decibels for different events
    float clap_snr_db_;   // e.g., 25 dB: A clap must be 25 dB louder than noise
    float speech_snr_db_; // e.g., 12 dB: Speech start must be 12 dB louder

    // Core state: estimated background noise level (in signal amplitude units)
    float noise_floor_;

    // Internal helper: converts dB to a linear multiplier (e.g., 20 dB -> factor of 10)
    float dbToLinear(float db);

public:
    // Constructor with default values. Tune these for your environment.
    AdaptiveThreshold(float noise_learning_rate = 0.001f,
                      float clap_snr = 25.0f,
                      float speech_snr = 12.0f);

    // MUST CALL this for each new audio chunk. It updates the noise_floor_ estimate.
    void processFrame(int32_t* pcm_data, uint32_t length);

    // Get the current dynamic thresholds. Call these in main loop.
    uint32_t getClapThreshold();
    uint32_t getSpeechThreshold();

    // For debugging: monitor the estimated noise via serial print.
    float getNoiseFloor() { return noise_floor_; }

    // Resets the estimator (e.g., if the system is moved to a new room).
    void reset(float initial_noise_estimate = 1000.0f);
};


#endif /* SRC_ADAPTIVE_THRESHOLD_H_ */
