#include <stdio.h>
#include <FlexCAN_T4.h>
#include <LiquidCrystal.h>

#if !defined(__IMXRT1062__)
#error Unsupported Teensy model, need 4.0
#endif
#define CAN_L_PIN 2

// Wspolne piny LCD 20x4
#define LCD_ROWS 4
#define LCD_COLS 20
const uint8_t rs = 9, en = 8, d4 = 7, d5 = 6, d6 = 5, d7 = 4;
LiquidCrystal lcd(rs, en, d4, d5, d6, d7);

#define lcd_printf(x, y, fmt, args...) { \
        char buf[LCD_COLS + 1]; \
        snprintf (buf, sizeof(buf), fmt , ## args); \
        lcd.setCursor (x, y); \
        lcd.print (buf); \
        }

// Przyciski menu (zwierane do GND)
const int btnZmien = 3;  // Pin 3 - zmiana opcji
const int btnOk = 16;    // Pin 16 - zatwierdzenie

int pozycjaMenu = 1;
int aktywnyProgram = 0;

// Wspolne magistrale CAN
FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> can_hs;
FlexCAN_T4<CAN2, RX_SIZE_256, TX_SIZE_16> can_ls;

typedef enum {
  CAN_HS,
  CAN_LS
} can_bus_id_t;

#define TSC ARM_DWT_CYCCNT
#define printf Serial.printf
#define CAN_MSG_SIZE 8
#define CEM_HS_ECU_ID 0x50
#define CEM_LS_ECU_ID 0x40
#define PIN_LEN 6
#define CAN_500KBPS 500000
#define CAN_250KBPS 250000
#define CAN_125KBPS 125000

extern "C" uint32_t set_arm_clock (uint32_t freq);

// Wspolna funkcja K-Line dla wszystkich 3 programow
void k_line_keep_alive() {
  uint8_t msg[] = { 0x84, 0x40, 0x13, 0xb2, 0xf0, 0x03, 0x7c };
  Serial3.write(msg, sizeof(msg));
}
// Funkcja sprawdzajaca, czy przytrzymano przycisk OK (Pin 16) przez 1.5 sekundy -> restart do menu
void sprawdzPowrotDoMenu() {
  if (digitalRead(btnOk) == LOW) {
    unsigned long czasStart = millis();
    while (digitalRead(btnOk) == LOW) {
      if (millis() - czasStart > 1500) { // Przytrzymano 1.5 sekundy
        lcd.clear();
        lcd_printf(0, 1, "  Powrot do menu... ");
        delay(500);
        SCB_AIRCR = 0x05FA0004; // Sprzetowy restart Teensy 4.0
      }
      delay(10);
    }
  }
}

// Deklaracje funkcji z pozostalych zakladek
namespace ProgramP1 { void setup(); void loop(); }
namespace ProgramP2 { void setup(); void loop(); }
namespace ProgramP3 { void setup(); void loop(); }

#include <EEPROM.h>

#define MAX_HISTORIA 5

struct ZapisanyWynik {
  uint8_t magic;       // 0xAA = poprawny wpis
  uint8_t platforma;   // 1 = P1, 2 = P2, 3 = P3
  uint8_t pin[6];      // PIN (6 bajtów P1/P2, 5 bajtów P3)
  uint8_t seed[3];     // SEED (dla P3)
  uint8_t key[3];      // KEY (dla P3)
  uint64_t dec_pin;    // DEC (dla P3)
};

ZapisanyWynik historia[MAX_HISTORIA];

void zapiszWynikEEPROM(uint8_t plat, uint8_t *p, uint8_t *s, uint8_t *k, uint64_t dec) {
  EEPROM.get(0, historia);

  for (int i = MAX_HISTORIA - 1; i > 0; i--) {
    historia[i] = historia[i - 1];
  }

  memset(&historia[0], 0, sizeof(ZapisanyWynik));
  historia[0].magic = 0xAA;
  historia[0].platforma = plat;

  if (plat == 1 || plat == 2) {
    memcpy(historia[0].pin, p, 6);
  } else if (plat == 3) {
    memcpy(historia[0].pin, p, 5);
    if (s) memcpy(historia[0].seed, s, 3);
    if (k) memcpy(historia[0].key, k, 3);
  }
  historia[0].dec_pin = dec;

  EEPROM.put(0, historia);
}

void rysujWpisHistorii(int nr) {
  lcd.clear();
  ZapisanyWynik &d = historia[nr];
  uint8_t poz = (nr + 1) % 10;

  if (d.magic != 0xAA) {
    lcd_printf(0, 0, "HISTORIA [%u/%u]:", poz, MAX_HISTORIA);
    lcd_printf(0, 1, "Brak zapisu");
    lcd_printf(0, 3, "Dalej nacisnij OK");
    return;
  }

  if (d.platforma == 1 || d.platforma == 2) {
    lcd_printf(0, 0, "[%u/%u] Volvo P%u:", poz, MAX_HISTORIA, d.platforma % 10);
    lcd_printf(0, 1, "PIN: %02x %02x %02x", d.pin[0], d.pin[1], d.pin[2]);
    lcd_printf(0, 2, "     %02x %02x %02x", d.pin[3], d.pin[4], d.pin[5]);
    lcd_printf(0, 3, "Dalej nacisnij OK");
  } else if (d.platforma == 3) {
    lcd_printf(0, 0, "[%u/%u] %02x%02x%02x%02x%02x", poz, MAX_HISTORIA, d.pin[0], d.pin[1], d.pin[2], d.pin[3], d.pin[4]);
    lcd_printf(0, 1, "DEC: %010llu", d.dec_pin);
    lcd_printf(0, 2, "S:%02x%02x%02x K:%02x%02x%02x", d.seed[0], d.seed[1], d.seed[2], d.key[0], d.key[1], d.key[2]);
    lcd_printf(0, 3, "Dalej nacisnij OK");
  }
}


void pokazOstatniWynik() {
  EEPROM.get(0, historia);

  int aktualnyNr = 0;
  rysujWpisHistorii(aktualnyNr);

  delay(300);
  while (true) {
    if (digitalRead(btnZmien) == LOW) {
      delay(50);
      if (digitalRead(btnZmien) == LOW) {
        aktualnyNr++;
        if (aktualnyNr >= MAX_HISTORIA) aktualnyNr = 0;
        rysujWpisHistorii(aktualnyNr);
        while (digitalRead(btnZmien) == LOW) { delay(10); }
      }
    }

    if (digitalRead(btnOk) == LOW) {
      delay(50);
      if (digitalRead(btnOk) == LOW) {
        while (digitalRead(btnOk) == LOW) { delay(10); }
        break;
      }
    }
    delay(10);
  }

  aktywnyProgram = 0;
  rysujMenu();
}


void rysujMenu() {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(pozycjaMenu == 1 ? "> Platforma P1" : "  Platforma P1");

  lcd.setCursor(0, 1);
  lcd.print(pozycjaMenu == 2 ? "> Platforma P2" : "  Platforma P2");

  lcd.setCursor(0, 2);
  lcd.print(pozycjaMenu == 3 ? "> Platforma P3" : "  Platforma P3");

  lcd.setCursor(0, 3);
  lcd.print(pozycjaMenu == 4 ? "> Ostatni wynik" : "  Ostatni wynik");
}


void setup() {
  pinMode(btnZmien, INPUT_PULLUP);
  pinMode(btnOk, INPUT_PULLUP);

  lcd.begin(LCD_COLS, LCD_ROWS);
  rysujMenu();
}

void loop() {
  if (aktywnyProgram == 0) {
    // Przycisk ZMIANA (Pin 3) - wymaga stabilnego wcisniecia przez 50 ms
    if (digitalRead(btnZmien) == LOW) {
      delay(50); // Czekamy 50 ms, aby odrzucic zaklocenia z palca
      if (digitalRead(btnZmien) == LOW) {
        pozycjaMenu++;
        if (pozycjaMenu > 4) pozycjaMenu = 1;
        rysujMenu();
        while (digitalRead(btnZmien) == LOW) { delay(10); } // Czekaj az puscisz przycisk
      }
    }

    // Przycisk OK (Pin 16) - wymaga stabilnego wcisniecia przez 50 ms
    if (digitalRead(btnOk) == LOW) {
      delay(50);
      if (digitalRead(btnOk) == LOW) {
        aktywnyProgram = pozycjaMenu;
        while (digitalRead(btnOk) == LOW) { delay(10); } // Czekaj az puscisz przycisk
        lcd.clear();
        
        if (aktywnyProgram == 1) ProgramP1::setup();
        if (aktywnyProgram == 2) ProgramP2::setup();
        if (aktywnyProgram == 3) ProgramP3::setup();
        if (aktywnyProgram == 4) pokazOstatniWynik();
      }
    }
  } 
  else {
    if (aktywnyProgram == 1) ProgramP1::loop();
    if (aktywnyProgram == 2) ProgramP2::loop();
    if (aktywnyProgram == 3) ProgramP3::loop();
    if (aktywnyProgram == 4) pokazOstatniWynik();
  }
}

