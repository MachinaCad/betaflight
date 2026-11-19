/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

// A virtual gyro is fed by a simulator at tens of hertz; sampling it at the
// 8 kHz real-sensor default only re-reads stale data while the 125 us gyro
// scheduling windows starve every other task on a hosted target.
#ifndef VIRTUAL_GYRO_SAMPLE_RATE_HZ
#define VIRTUAL_GYRO_SAMPLE_RATE_HZ 1000
#endif

struct accDev_s;
extern struct accDev_s *virtualAccDev;
bool virtualAccDetect(struct accDev_s *acc);
void virtualAccSet(struct accDev_s *acc, int16_t x, int16_t y, int16_t z);

struct gyroDev_s;
extern struct gyroDev_s *virtualGyroDev;
bool virtualGyroDetect(struct gyroDev_s *gyro);
void virtualGyroSet(struct gyroDev_s *gyro, int16_t x, int16_t y, int16_t z);

// The virtual gyro's sample rate. VIRTUAL_GYRO_SAMPLE_RATE_HZ is the default; a lockstep simulator
// that delivers one gyro sample per state packet sets the board's rate instead (Machina fork,
// sitl.c --gyro-rate), so the loop, the filters and the RPM notch ceiling follow the board. Only
// the rates Betaflight's gyro drivers sample at are accepted (gyro_sync.c): it returns false for
// any other rate and keeps the current one.
bool virtualGyroSetSampleRateHz(uint16_t sampleRateHz);
uint16_t virtualGyroSampleRateHz(void);
void virtualGyroApplySampleRate(struct gyroDev_s *gyro);
