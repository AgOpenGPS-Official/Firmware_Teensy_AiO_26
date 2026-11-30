// Firmware_Teensy_AiO-New-Dawn is copyright 2025 by the AOG Group
// Firmware_Teensy_AiO-New-Dawn is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
// Firmware_Teensy_AiO-New-Dawn is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
// You should have received a copy of the GNU General Public License along with Firmware_Teensy_AiO-New-Dawn. If not, see <https://www.gnu.org/licenses/>.
// Like most Arduino code, portions of this are based on other open source Arduino code with a compatiable license.

#ifndef STEER_SIDE_BALANCE_H
#define STEER_SIDE_BALANCE_H

#include <stdint.h>

// Left / right steering balance.
//
// Some steering does not answer the same to each side: a single-rod cylinder turns the wheels
// faster one way at the same PWM (the rod side holds less oil), and a valve can need more PWM to
// start moving one way. Two values, sent in PGN 251 bytes 10 and 11 (knowledge/PGN.md), let each
// side be driven alike. AgOpenGPS sends 0 in both bytes, and with both at 0 every output is the
// same as without this, bit for bit.
//
// - balance, -50..50: the faster side gets (100 - n) % of its drive above its Min To Move.
// - minExtra, -50..50: one side's Min To Move is the setting + n.
// + is the right side, - the left. The side is the way the WHEELS must go, before the motor
// direction (Invert Motor): with angleError = actual - target, a negative output means the angle
// must go up, to the right.
//
// The balance only ever lowers the output, and the extra never takes a side's Min To Move above
// the Max Limit (highPWM): nothing here drives a side harder than the operator's Max Limit.
//
// Plain C++ with no Arduino dependency, so the arithmetic can be checked on a PC.
struct SteerSideBalance {
    static constexpr int8_t LIMIT = 50;

    int8_t balance = 0;
    int8_t minExtra = 0;

    static int8_t clampSide(int8_t v) {
        return v > LIMIT ? LIMIT : (v < -LIMIT ? -LIMIT : v);
    }

    // Takes the two bytes of PGN 251. Returns true when either value changed.
    bool take(int8_t newBalance, int8_t newMinExtra) {
        const int8_t b = clampSide(newBalance);
        const int8_t m = clampSide(newMinExtra);
        if (b == balance && m == minExtra) return false;
        balance = b;
        minExtra = m;
        return true;
    }

    // The Min To Move of the side the wheels are driven to. The extra never takes it above the
    // Max Limit (it stays at the setting when the setting is already above it).
    uint8_t sideMin(uint8_t minPWM, uint8_t highPWM, bool toRight) const {
        const int extra = toRight ? minExtra : -minExtra;
        if (extra <= 0) return minPWM;
        int m = (int)minPWM + extra;
        const int cap = highPWM > minPWM ? highPWM : minPWM;
        if (m > cap) m = cap;
        return (uint8_t)m;
    }

    // The share (%) of the drive above Min To Move that side gets.
    uint8_t sidePct(bool toRight) const {
        const int b = toRight ? balance : -balance;
        return b > 0 ? (uint8_t)(100 - b) : 100;
    }

    // Applies the balance to an output that already holds the side's Min To Move and the Max
    // Limit. Only the part above Min To Move is scaled, so the output never goes up.
    int16_t scale(int16_t pwmDrive, uint8_t sideMinPWM, bool toRight) const {
        const uint8_t pct = sidePct(toRight);
        if (pct >= 100 || pwmDrive == 0) return pwmDrive;
        int32_t mag = pwmDrive < 0 ? -(int32_t)pwmDrive : (int32_t)pwmDrive;
        if (mag > sideMinPWM) mag = sideMinPWM + ((mag - sideMinPWM) * pct + 50) / 100;
        return (int16_t)(pwmDrive < 0 ? -mag : mag);
    }
};

#endif // STEER_SIDE_BALANCE_H
