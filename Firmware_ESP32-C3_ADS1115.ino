#include "LambdaCtrl.h"

tCfg Cfg;
tAbl Abl;
tInputs In;
tOutputs Out;
tCj125 Cj;

FastPID HeaterPid;
Preferences prefs;
Adafruit_ADS1115 ads;

uint8_t AdsCurrentCh = ADS_CH_USUP;
ads_poll_state_t AdsPollState = ADS_POLL_IDLE;
uint32_t AdsConvStartUs = 0;

void setup() {
	memset((void*)&Abl, 0, sizeof(Abl));
	memset((void*)&In, 0, sizeof(In));
	memset((void*)&Out, 0, sizeof(Out));
	memset((void*)&Cj, 0, sizeof(Cj));

	/* Konfiguration aus ESP32-NVS laden (falls vorhanden) */
	prefs.begin("bl49sp", true);
	if (prefs.getBytesLength("cfg") == sizeof(Cfg)) {
		prefs.getBytes("cfg", &Cfg, sizeof(Cfg));
	}
	prefs.end();

	/* Digitale I/Os */
	pinMode(CJ125_NSS_PIN, OUTPUT);
	pinMode(LED_STATUS_POWER, OUTPUT);
	pinMode(LED_STATUS_HEATER, OUTPUT);
	pinMode(EN_INPUT_PIN, INPUT_PULLUP);

	digitalWrite(CJ125_NSS_PIN, HIGH);
	digitalWrite(LED_STATUS_POWER, LOW);
	digitalWrite(LED_STATUS_HEATER, LOW);

	/* PWM für Heizung (122 Hz) und Lambda-Ausgang per LEDC */
	ledcAttach(HEATER_OUTPUT_PIN, HEATER_PWM_FREQ, HEATER_PWM_RES_BITS);
	ledcAttach(LAMBDA_PWM_OUTPUT_PIN, LAMBDA_PWM_FREQ, LAMBDA_PWM_RES_BITS);
	ledcWrite(HEATER_OUTPUT_PIN, 0);
	ledcWrite(LAMBDA_PWM_OUTPUT_PIN, 0);

	/* PID initialisieren */
	HeaterPid.configure(17.0, 3.0, 0.7, 100, 8, false);

	/* SPI Mode 1 für Bosch CJ125 */
	SPI.begin(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, CJ125_NSS_PIN);

	/* I2C (400 kHz) für MCP4725 DAC und ADS1115 ADC */
	Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 400000);

	Serial.begin(115200);

	/* ADS1115 initialisieren */
	if (!ads.begin(ADS1115_ADDR, &Wire)) {
		Serial.println("ADS1115 nicht gefunden!");
	}
	ads.setGain(GAIN_ONE);                // ±4.096 V (nur nutzen, wenn Eingangsspannung <= VDD!)
	ads.setDataRate(RATE_ADS1115_860SPS); // ~1.16 ms Wandlungszeit bei 860 SPS
	AdsPollState = ADS_POLL_IDLE;
	AdsCurrentCh = ADS_CH_USUP;

	delay(250);
}

void loop() {
	Inputs(&In);
	Abl.Tick = millis();

	/* Referenz- und Versorgungsspannung anhand der ADS1115-Werte berechnen */
	Abl.RefVoltage = (int16_t)((float)In.URef * ADS_MV_PER_LSB);
	Abl.VoltageOffset = 1225 - Abl.RefVoltage;

	/* Beispiel: bei einem 1:10-Spannungsteiler am ADS1115-Eingang */
	float uSupPinMv = (float)In.USup * ADS_MV_PER_LSB;
	Abl.SupplyVoltage = Abl.VoltageOffset + (int16_t)(uSupPinMv * 10.0f);

	if (CheckUBatt() == false) {
		if (Abl.Mode != PRESET) Abl.Mode = PRESET;
	}

	switch (Abl.Mode) {
	case INVALID:
		Abl.Mode = PRESET;
		break;
	case PRESET:
		Preset();
		break;
	case START:
		Start();
		break;
	case CALIBRATION:
		Calibrate();
		break;
	case IDLE:
		Idle();
		break;
	case CONDENSATE:
		Condensate();
		break;
	case PREHEAT:
		Preheat();
		break;
	case RUNNING:
		Running();
		break;
	case ERROR:
		Error();
		break;
	default:
		Abl.Mode = PRESET;
		break;
	}

	Outputs(&Out);

	if ((Abl.Tick - Abl.LastSerialTick) >= 150) {
		if (Abl.Mode == PRESET) {
			Out.Led1 ^= 1;
		}

#if (DEBUG > 1)
		Serial.print("UR:");
		Serial.println(In.UR);
		Serial.print("UA:");
		Serial.println(In.UA);
		Serial.print("IP:");
		Serial.println(Cj.IP);
#endif
#if (DEBUG > 0)
		Serial.print("Mode:");
		Serial.println(ModeName[Abl.Mode]);
		Serial.print("Supply:");
		Serial.println(Abl.SupplyVoltage / 1000.0f);
		if (Abl.CjState != cjERROR) {
			Serial.print("Lambda:");
			Serial.println(Abl.Lambda / 100.0f);
		} else {
			Serial.print("Cj:");
			Serial.println(Abl.CjState, HEX);
		}
#endif
		Abl.LastSerialTick = Abl.Tick;
	}
}
