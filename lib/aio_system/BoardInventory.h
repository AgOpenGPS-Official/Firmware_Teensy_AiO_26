// Firmware_Teensy_AiO-New-Dawn is copyright 2025 by the AOG Group
// Firmware_Teensy_AiO-New-Dawn is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
// Firmware_Teensy_AiO-New-Dawn is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
// You should have received a copy of the GNU General Public License along with Firmware_Teensy_AiO-New-Dawn. If not, see <https://www.gnu.org/licenses/>.
// Like most Arduino code, portions of this are based on other open source Arduino code with a compatiable license.

// BoardInventory.h - Einmalige Bestandsaufnahme der I2C-Bausteine beim Start
//
// WARUM ES DAS GIBT
// -----------------
// Nicht jede Platine ist voll bestueckt. Fehlt der PCA9685 auf 0x44 (Section
// Control), laeuft MachineProcessor heute in LOG_ERROR + return false und das
// ganze Modul ist tot - obwohl die restliche Firmware einwandfrei arbeiten
// koennte. Fehlt der PCA9685 auf 0x70, ist nur das LED-Modul betroffen.
//
// Deshalb wird der Bestand EINMAL geprobt und die Module fragen danach ab,
// statt beim Fehlen eines Chips in einen Fehlerpfad zu laufen.
//
// WAS ERKENNBAR IST - UND WAS NICHT
// ---------------------------------
// Per I2C erkennbar (alles, was hier geprobt wird):
//   0x20..0x27  MCP23017    I/O-Expander
//   0x44        PCA9685     Section Control / Danfoss-Ventil
//   0x70        PCA9685     LED-Treiber
//   0x48..0x4B  ADS1115     externer ADC
//   0x4A/0x4B   BNO08x      IMU
//
// NICHT erkennbar: der PWM-Motortreiber (DRV8701 / Cytron MD30C / IBT-2).
// Der haengt an PWM-Pins und einem nFAULT-Pin, hat keinen I2C-Anschluss. Er
// bleibt deshalb bei der Konfiguration (PGN251 Byte 8) bzw. beim Keya-CAN-
// Heartbeat - siehe MotorDriverManager.
//
// ACHTUNG 0x4A/0x4B: Diese Adresse ist doppeldeutig. Ein BNO08x sitzt dort,
// aber ein ADS1115 mit ADDR->SDA/SCL ebenfalls. I2CManager::identifyDevice()
// nimmt BNO08x an. Bei den AiO-Platinen ist 0x4A der BNO - wer eine Platine
// ohne IMU aber mit ADS1115 auf 0x4A hat, sieht hier ein falsches "BNO08x
// vorhanden". Das ist bewusst in Kauf genommen, weil beide Bausteine an dieser
// Adresse nicht unterscheidbar sind, ohne chipspezifische Register zu lesen.
#ifndef BOARD_INVENTORY_H
#define BOARD_INVENTORY_H

#include <Arduino.h>
#include <Wire.h>

// Ergebnis der Bestandsaufnahme. Alle Flags sind false, solange nicht geprobt
// wurde - "false" heisst also "nicht gefunden ODER noch nicht geprobt". Ob
// ueberhaupt geprobt wurde, sagt 'probed'.
struct BoardInventory {
    bool mcp23017       = false;  // 0x20..0x27
    bool pca9685Section = false;  // 0x44   Section Control / Danfoss
    bool pca9685Led     = false;  // 0x70   LED-Treiber
    bool ads1115        = false;  // 0x48/0x49 (0x4A/0x4B siehe oben)
    bool bno08x         = false;  // 0x4A/0x4B

    bool     probed         = false;
    uint32_t probedAtMs     = 0;
    uint32_t probeDurationUs = 0;
    uint8_t  addressCount   = 0;      // Anzahl tatsaechlich antwortender Adressen
    uint8_t  addresses[8]   = {0};    // ... und welche (fuer Log und Web-UI)
};

class BoardInventoryManager {
public:
    BoardInventoryManager();
    ~BoardInventoryManager() = default;

    // Einmal beim Start aufrufen, nachdem die I2C-Busse initialisiert sind.
    // Pingt NUR die bekannten Adressen (nicht 0x08..0x77), damit ein
    // fehlbestuecker oder haengender Bus nicht 112 mal in ein Timeout laeuft.
    // Rueckgabe: true, wenn mindestens ein bekannter Baustein antwortet.
    bool probe();

    // Zugriff auf das Ergebnis
    const BoardInventory& get() const { return inv; }
    bool isProbed() const { return inv.probed; }
    bool hasSectionDriver() const { return inv.pca9685Section; }
    bool hasLedDriver() const { return inv.pca9685Led; }
    bool hasMCP23017() const { return inv.mcp23017; }
    bool hasADS1115() const { return inv.ads1115; }
    bool hasBNO08x() const { return inv.bno08x; }

    // Einzeilige Zusammenfassung ins Log (INFO). Wird von probe() aufgerufen.
    void logSummary() const;

    // Einzelner Adress-Ping mit Timeout - auch fuer Module, die selbst pruefen
    // wollen. Setzt den Wire-Timeout nicht zurueck; das macht nur probe().
    static bool ping(uint8_t address);

private:
    BoardInventory inv;

    void markFound(uint8_t address);
};

// Global instance following established pattern (wie i2cManager)
extern BoardInventoryManager boardInventory;

#endif // BOARD_INVENTORY_H
