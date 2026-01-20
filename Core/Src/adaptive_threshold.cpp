/*
 * adaptive_threshold.cpp
 *
 *  Created on: Jan 20, 2026
 *      Author: nunu
 */


#include "adaptive_threshold.h"
#include <algorithm> // For std::max

// Initialize with default or provided parameters.
AdaptiveThreshold::AdaptiveThreshold(float noise_learning_rate,
                                     float clap_snr,
                                     float speech_snr)
    : noise_learning_rate_(noise_learning_rate),
      clap_snr_db_(clap_snr),
      speech_snr_db_(speech_snr),
      noise_floor_(1000.0f) // Initial guess. Will adapt quickly.
{}

// Convert decibels (dB) to a linear scale factor.
// For amplitude: factor = 10^(dB/20). We use a simplified model here.
float AdaptiveThreshold::dbToLinear(float db) {
    return powf(10.0f, db / 20.0f);
}

// THE HEART OF THE SYSTEM.
// Updates the noise floor estimate using a simple IIR (Infinite Impulse Response) filter.
// Key idea: Only update the estimate when current energy is LOW, assuming it's just noise.
void AdaptiveThreshold::processFrame(int32_t* pcm_data, uint32_t length) {
    float frame_energy = 0.0f;

    // 1. Calculate the average absolute amplitude of this audio frame.
    for (uint32_t i = 0; i < length; ++i) {
        frame_energy += fabsf(static_cast<float>(pcm_data[i]));
    }
    frame_energy /= length;

    // 2. Update noise floor estimate using a "noise gate" logic.
    if (frame_energy < 2.0f * noise_floor_) {
        // This frame is likely mostly noise. Update the estimate slowly.
        noise_floor_ = (1.0f - noise_learning_rate_) * noise_floor_
                       + noise_learning_rate_ * frame_energy;
    }
    // Optional: If the environment suddenly becomes very quiet, adapt faster.
    else if (frame_energy < 0.5f * noise_floor_) {
        noise_floor_ = 0.99f * noise_floor_ + 0.01f * frame_energy;
    }

    // 3. Prevent the estimate from becoming zero (which would cause division errors).
    noise_floor_ = std::max(noise_floor_, 1.0f);
}

/*
	//another approach?

 void AdaptiveThreshold::processFrame(int32_t* pcm_data, uint32_t length) {
    float frame_energy = 0.0f;
    for (uint32_t i = 0; i < length; ++i) {
        frame_energy += fabsf(static_cast<float>(pcm_data[i]));
    }
    frame_energy /= length;

    // Maintain TWO estimates:
    static float fast_noise = noise_floor_; // Reacts quickly to changes.
    float& slow_noise = noise_floor_;       // Your original, stable estimate.

    // Update fast estimate (aggressive learning).
    fast_noise = 0.95f * fast_noise + 0.05f * frame_energy;

    // Update slow estimate (conservative, noise-gated).
    if (frame_energy < 2.0f * slow_noise) {
        slow_noise = (1.0f - noise_learning_rate_) * slow_noise
                     + noise_learning_rate_ * frame_energy;
    }

    // Use the WORST-CASE (higher) of the two estimates for safety.
    // This prevents a brief quiet moment from making the system overly sensitive.
    noise_floor_ = std::max(slow_noise, fast_noise * 0.7f);
    noise_floor_ = std::max(noise_floor_, 1.0f);
}
 */

// Calculate the clap threshold based on current noise and target SNR.
uint32_t AdaptiveThreshold::getClapThreshold() {
    float linear_factor = dbToLinear(clap_snr_db_);
    float threshold = noise_floor_ * linear_factor;
    // Clamp the threshold to a sensible range.
    return static_cast<uint32_t>(std::max(1000.0f, std::min(threshold, 50000.0f)));
}

// Calculate the speech detection threshold (typically lower than clap).
uint32_t AdaptiveThreshold::getSpeechThreshold() {
    float linear_factor = dbToLinear(speech_snr_db_);
    float threshold = noise_floor_ * linear_factor;
    return static_cast<uint32_t>(std::max(500.0f, std::min(threshold, 30000.0f)));
}

void AdaptiveThreshold::reset(float initial_noise_estimate) {
    noise_floor_ = initial_noise_estimate;
}

