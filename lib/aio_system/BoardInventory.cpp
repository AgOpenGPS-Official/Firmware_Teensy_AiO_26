// Firmware_Teensy_AiO-New-Dawn is copyright 2025 by the AOG Group
// Firmware_Teensy_AiO-New-Dawn is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
// Firmware_Teensy_AiO-New-Dawn is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
// You should have received a copy of the GNU General Public License along with Firmware_Teensy_AiO-New-Dawn. If not, see <https://www.gnu.org/licenses/>.
// Like most Arduino code, portions of this are based on other open source Arduino code with a compatiable license.

// BoardInventory.cpp - siehe BoardInventory.h fuer den Hintergrund
#include "BoardInventory.h"
#include "EventLogger.h"

// Global instance following established pattern
BoardInventoryManager boardInventory;

// Die bekannten Adressen der AiO-Platine. Bewusst eine Liste und NICHT der
// volle Bereich 0x08..0x77: 14 Adressen mit je max. 2 ms Timeout sind ~30 ms,
// der volle Bereich waere 112 mal Timeout - das ist der Grund, warum
// I2CManager::detectDevices() nie aufgerufen wird ("can hang with misbehaving
// devices").
//
// 0x20..0x27  MCP23017 (Adresspins A0..A2, hier meist nur 0x20 bestueckt)
// 0x44        PCA9685 #1 - Section Control und Danfoss-Ventil
// 0x70        PCA9685 #2 - LED
// 0x48/0x49   ADS1115 (ADDR->GND / ADDR->VDD)
// 0x4A/0x4B   BNO08x - siehe Doppeldeutigkeit im Header
static const uint8_t KNOWN_ADDRESSES[] = {
    0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27,
    0x44,
    0x48, 0x49,
    0x4A, 0x4B,
    0x70
};
static const uint8_t KNOWN_ADDRESS_COUNT = sizeof(KNOWN_ADDRESSES) / sizeof(KNOWN_ADDRESSES[0]);

BoardInventoryManager::BoardInventoryManager() {
    inv = BoardInventory();
}

bool BoardInventoryManager::ping(uint8_t address) {
    Wire.beginTransmission(address);
    return (Wire.endTransmission() == 0);
}

void BoardInventoryManager::markFound(uint8_t address) {
    if (address >= 0x20 && address <= 0x27) {
        inv.mcp23017 = true;
    } else if (address == 0x44) {
        inv.pca9685Section = true;
    } else if (address == 0x70) {
        inv.pca9685Led = true;
    } else if (address == 0x48 || address == 0x49) {
        inv.ads1115 = true;
    } else if (address == 0x4A || address == 0x4B) {
        inv.bno08x = true;
    } else {
        return;  // unbekannt - nicht in die Adressliste aufnehmen
    }

    if (inv.addressCount < sizeof(inv.addresses)) {
        inv.addresses[inv.addressCount++] = address;
    }
}

bool BoardInventoryManager::probe() {
    inv = BoardInventory();
    uint32_t startUs = micros();

    // Kurzer Timeout: Ohne ihn kostet jede nicht bestueckte Adresse den
    // Teensyduino-Standard (50 ms). Bei 14 Adressen waere das fast eine
    // Sekunde Startverzoegerung.
    Wire.setTimeout(2);

    for (uint8_t i = 0; i < KNOWN_ADDRESS_COUNT; i++) {
        const uint8_t address = KNOWN_ADDRESSES[i];

        bool ack = ping(address);
        if (!ack) {
            // Der PCA9685 braucht nach dem Einschalten bis zu ~1 ms, bevor er
            // ACK gibt. Ein Retry kostet nur 1 ms und verhindert ein falsches
            // "nicht vorhanden" direkt nach dem Power-On.
            delay(1);
            ack = ping(address);
        }

        if (ack) {
            markFound(address);
        }
    }

    // Teensyduino-Standard wiederherstellen. Das Projekt setzt sonst nirgends
    // einen Timeout, der alte Wert ist also der Default.
    Wire.setTimeout(50);

    inv.probed = true;
    inv.probedAtMs = millis();
    inv.probeDurationUs = micros() - startUs;

    logSummary();
    return inv.addressCount > 0;
}

void BoardInventoryManager::logSummary() const {
    LOG_INFO(EventSource::SYSTEM,
             "Board inventory: MCP23017=%s PCA9685(SC@0x44)=%s PCA9685(LED@0x70)=%s ADS1115=%s BNO08x=%s - %u von %u Adressen, %lu us",
             inv.mcp23017 ? "yes" : "NO",
             inv.pca9685Section ? "yes" : "NO",
             inv.pca9685Led ? "yes" : "NO",
             inv.ads1115 ? "yes" : "NO",
             inv.bno08x ? "yes" : "NO",
             (unsigned)inv.addressCount,
             (unsigned)KNOWN_ADDRESS_COUNT,
             (unsigned long)inv.probeDurationUs);

    if (inv.addressCount > 0) {
        char list[40];
        int pos = 0;
        for (uint8_t i = 0; i < inv.addressCount && pos < (int)sizeof(list) - 5; i++) {
            pos += snprintf(list + pos, sizeof(list) - pos, "%s0x%02X", (i == 0) ? "" : ",", inv.addresses[i]);
        }
        LOG_DEBUG(EventSource::SYSTEM, "  antwortende Adressen: %s", list);
    }

    // Fehlende Bausteine sind kein Fehler, aber sie sollen im Log auffallen -
    // sonst sucht man beim Inbetriebnehmen einer neuen Platine lange.
    if (!inv.pca9685Section) {
        LOG_WARNING(EventSource::SYSTEM,
                    "Kein PCA9685 auf 0x44 - Section Control und Danfoss-Ventil sind auf dieser Platine nicht verfuegbar");
    }
    if (!inv.pca9685Led) {
        LOG_WARNING(EventSource::SYSTEM,
                    "Kein PCA9685 auf 0x70 - die Front-LEDs sind auf dieser Platine nicht verfuegbar");
    }
    if (!inv.bno08x) {
        LOG_INFO(EventSource::SYSTEM,
                 "Kein BNO08x auf 0x4A/0x4B - kein IMU (Heading kommt dann nur aus Dual-Antenne oder Kurs)");
    }
}
