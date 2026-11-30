#include "LambdaCtrl.h"

#define CJ_LSU_ARRAY_SIZE 24

static const int16_t cjLsu49Ip[CJ_LSU_ARRAY_SIZE] = {
	-2000, -1602, -1243, -927, -800, -652, -405, -183, -106, -40, 0,
	15, 97, 193, 250, 329, 671, 938, 1150, 1385, 1700, 2000, 2150, 2250
};

static const int16_t cjLsu49Lambda[CJ_LSU_ARRAY_SIZE] = {
	65, 70, 75, 80, 82, 85, 90, 95, 97, 99, 100,
	101, 105, 110, 113, 117, 142, 170, 199, 243, 341, 539, 750, 1011
};

static uint16_t adsChannelToMux(uint8_t ch) {
	switch (ch) {
		case ADS_CH_USUP:  return ADS1X15_REG_CONFIG_MUX_SINGLE_0;
		case ADS_CH_UVREF: return ADS1X15_REG_CONFIG_MUX_SINGLE_1;
		case ADS_CH_UR:    return ADS1X15_REG_CONFIG_MUX_SINGLE_2;
		case ADS_CH_UA:    return ADS1X15_REG_CONFIG_MUX_SINGLE_3;
		default:           return ADS1X15_REG_CONFIG_MUX_SINGLE_0;
	}
}

static void storeAdsChannelValue(tInputs* In, uint8_t ch, int16_t rawVal) {
	switch (ch) {
		case ADS_CH_USUP:  In->USup = rawVal; break;
		case ADS_CH_UVREF: In->URef = rawVal; break;
		case ADS_CH_UR:    In->UR   = rawVal; break;
		case ADS_CH_UA:    In->UA   = rawVal; break;
		default: break;
	}
}

void Inputs(tInputs* In) {
	uint32_t nowUs = micros();
	In->EN = digitalRead(EN_INPUT_PIN);

	if (AdsPollState == ADS_POLL_IDLE) {
		ads.startADCReading(adsChannelToMux(AdsCurrentCh), /*continuous=*/false);
		AdsConvStartUs = nowUs;
		AdsPollState = ADS_POLL_CONVERTING;
	} else if (AdsPollState == ADS_POLL_CONVERTING) {
		if (ads.conversionComplete() || ((nowUs - AdsConvStartUs) >= ADS_CONV_TIMEOUT_US)) {
			int16_t rawVal = ads.getLastConversionResults();
			storeAdsChannelValue(In, AdsCurrentCh, rawVal);

			AdsCurrentCh = (uint8_t)((AdsCurrentCh + 1U) % 4U);
			ads.startADCReading(adsChannelToMux(AdsCurrentCh), /*continuous=*/false);
			AdsConvStartUs = micros();
			AdsPollState = ADS_POLL_CONVERTING;
		}
	}
}

void Outputs(tOutputs* Out) {
	ledcWrite(HEATER_OUTPUT_PIN, Out->Heater);
	ledcWrite(LAMBDA_PWM_OUTPUT_PIN, Out->Wbl);

	digitalWrite(LED_STATUS_POWER, Out->Led1);
	digitalWrite(LED_STATUS_HEATER, Out->Led2);

	ComDac(DAC1_ADDR, Out->Dac1);
}

uint16_t ComCj(uint16_t data) {
	uint8_t msb, lsb;

	SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
	digitalWrite(CJ125_NSS_PIN, LOW);
	msb = SPI.transfer((uint8_t)(data >> 8));
	lsb = SPI.transfer((uint8_t)(data & 0xFF));
	digitalWrite(CJ125_NSS_PIN, HIGH);
	SPI.endTransaction();

	return (uint16_t)(((uint16_t)msb << 8) | lsb);
}

void ComDac(uint8_t addr, uint16_t data) {
	Wire.beginTransmission(addr);
	Wire.write(MCP4725_CMD_WRITEDAC);
	Wire.write((uint8_t)(data / 16));
	Wire.write((uint8_t)((data % 16) << 4));
	Wire.endTransmission();
}

uint8_t CheckUBatt(void) {
	uint8_t ret;

	if (Abl.SupplyVoltage < USUP_MIN_ERR || Abl.SupplyVoltage > USUP_MAX_ERR) {
		Abl.SupplyErrCnt++;
		if (Abl.SupplyErrCnt > USUP_ERR_CNT) {
			ret = false;
			Abl.SupplyErrCnt = 0;
		} else {
			ret = true;
		}
	} else {
		Abl.SupplyErrCnt = 0;
		ret = true;
	}

	return ret;
}

int16_t CalcLambda(void) {
	int16_t ret;

	if (In.UA == Abl.UAOpt) {
		ret = 100;
	} else {
		float UAActVolt = ((float)In.UA * ADS_MV_PER_LSB) / 1000.0f;
		float UAOptVolt = ((float)Abl.UAOpt * ADS_MV_PER_LSB) / 1000.0f;
		float UADelta = (UAActVolt - UAOptVolt);

		float Amplifier = 17.0f;
		if (Abl.CjMode == cjNORMALV8) {
			Amplifier = 8.0f;
		}

		Cj.IP = (int16_t)((UADelta * CJ_PUMP_FACTOR) / (CJ_PUMP_RES_SHUNT * Amplifier) * 1000.0f);
		ret = Interpolate(Cj.IP);
	}

	return ret;
}

int16_t Interpolate(int16_t Ip) {
	uint8_t i = 0;
	float y = 0.0f;
	float x0, x1, y0, y1, m, b;

	if (Ip <= cjLsu49Ip[0]) {
		y = (float)cjLsu49Lambda[0];
	} else if (Ip >= cjLsu49Ip[CJ_LSU_ARRAY_SIZE - 1]) {
		y = (float)cjLsu49Lambda[CJ_LSU_ARRAY_SIZE - 1];
	}

	while ((i < CJ_LSU_ARRAY_SIZE - 1) && (y == 0.0f)) {
		if (cjLsu49Ip[i] == Ip) {
			y = (float)cjLsu49Lambda[i];
		} else if ((cjLsu49Ip[i] <= Ip) && (Ip <= cjLsu49Ip[i + 1])) {
			x0 = (float)cjLsu49Ip[i];
			x1 = (float)cjLsu49Ip[i + 1];
			y0 = (float)cjLsu49Lambda[i];
			y1 = (float)cjLsu49Lambda[i + 1];

			m = (y1 - y0) / (x1 - x0);
			b = y1 - (x1 * m);
			y = ((float)Ip * m) + b;
		}
		i++;
	}

	return (int16_t)y;
}

void Preset(void) {
	static uint8_t n;
	Abl.Mode = PRESET;

	Abl.Lambda = 100;
	Out.Dac1 = VoltageTo12BitDac(LambdaToVoltage(100));
	Out.Wbl = VoltageTo8BitDac(LambdaToVoltage(100));
	Out.Heater = 0;
	Out.Led2 = LOW;

	Abl.Flags = 0;
	Abl.UAOpt = 0;
	Abl.UROpt = 0;
	Abl.CjState = cjINVALID;
	Abl.CjMode = cjINVALID;
	Abl.CjErrCnt = 0;
	Abl.HeatState = 0;

	if ((USUP_MIN_OK < Abl.SupplyVoltage) && (Abl.SupplyVoltage < USUP_MAX_OK)) {
		n++;
		if (n >= START_CONF_CNT) {
			Abl.Mode = START;
			n = 0;
		}
	} else {
		n = 0;
	}
}

void Start(void) {
	static uint8_t n;
	Abl.Mode = START;
	Abl.CjState = ComCj(CJ125_DIAG_REG_REQUEST);

	if ((Abl.CjState & CJ125_DIAG_REG_STATUS_OK) == CJ125_DIAG_REG_STATUS_OK) {
		n++;
		if (n >= CJ_OK_CONF_CNT) {
			Abl.Mode = CALIBRATION;
			n = 0;
		}
	} else {
		n = 0;
	}
}

void Calibrate(void) {
	static uint8_t n;
	Abl.Mode = CALIBRATION;

	if (Abl.CjMode != cjCALIBRATION) {
		ComCj(CJ125_INIT_REG1_MODE_CALIBRATE);
		Abl.CjMode = cjCALIBRATION;
		n = 0;
		Abl.LastCjTick = Abl.Tick;
	}

	if ((Abl.Tick - Abl.LastCjTick) >= CJ_CALIBRATION_PERIOD) {
		if (((UA_MIN_VALUE < In.UA) && (In.UA < UA_MAX_VALUE)) &&
		    ((UR_MIN_VALUE < In.UR) && (In.UR < UR_MAX_VALUE))) {
			Abl.UAOpt += In.UA;
			Abl.UROpt += In.UR;
			Out.Led1 ^= 1;
			n++;
		}

		if (n >= CJ_CALIBRATION_SAMPLES) {
			Abl.UAOpt /= CJ_CALIBRATION_SAMPLES;
			Abl.UROpt /= CJ_CALIBRATION_SAMPLES;
			Out.Led1 = HIGH;
			Abl.Mode = IDLE;
			Serial.print("UA:");
			Serial.println(Abl.UAOpt);
			Serial.print("UR:");
			Serial.println(Abl.UROpt);
			n = 0;
		}
		Abl.LastCjTick = Abl.Tick;
	}
}

void Idle(void) {
	static uint32_t ledtick;
	Abl.Mode = IDLE;

	if (Abl.CjMode != cjNORMALV8) {
		ComCj(CJ125_INIT_REG1_MODE_NORMAL_V8);
		Abl.CjMode = cjNORMALV8;
		ledtick = Abl.Tick;
	}

	if ((Abl.Tick - ledtick) >= 250) {
		Out.Led2 ^= 1;
		ledtick = Abl.Tick;
	}

	if (In.EN == LOW) {
		Abl.Mode = CONDENSATE;
		Out.Led2 = LOW;
	}
}

void Condensate(void) {
	static uint32_t ledtick;
	Abl.Mode = CONDENSATE;

	if (Abl.HeatState != CONDENSATE) {
		Abl.HeatState = CONDENSATE;
		Abl.LastHeatTick = ledtick = Abl.Tick;
	}

	Out.Heater = (uint8_t)((uint32_t)PROBE_CONDENSATE_VOLT * 255UL / (uint32_t)Abl.SupplyVoltage);
	if (Out.Heater > PROBE_CONDENSATE_LIMIT) {
		Out.Heater = PROBE_CONDENSATE_LIMIT;
	}

	if ((Abl.Tick - Abl.LastHeatTick) >= PROBE_CONDENSATE_PERIOD) {
		Abl.Mode = PREHEAT;
	}

	if ((Abl.Tick - ledtick) >= 100) {
		Out.Led2 ^= 1;
		ledtick = Abl.Tick;
	}
}

void Preheat(void) {
	static uint8_t start, step, end;
	Abl.Mode = PREHEAT;

	if (Abl.HeatState != PREHEAT) {
		Abl.HeatState = PREHEAT;
		Abl.LastHeatTick = Abl.Tick;
		Abl.StartHeatTick = Abl.Tick;

		start = (uint8_t)(8000UL * 255UL / (uint32_t)Abl.SupplyVoltage);
		step = (uint8_t)((uint32_t)PROBE_PREHEAT_STEP * 255UL / (uint32_t)Abl.SupplyVoltage);
		if (Abl.SupplyVoltage < PROBE_PREHEAT_MAX) {
			end = 255;
		} else {
			end = (uint8_t)((uint32_t)PROBE_PREHEAT_MAX * 255UL / (uint32_t)Abl.SupplyVoltage);
		}
		Out.Heater = start;
	}

	if ((Abl.Tick - Abl.LastHeatTick) >= PROBE_PREHEAT_PERIOD) {
		Out.Led2 ^= 1;
		if ((Out.Heater >= end) || (In.UR < Abl.UROpt)) {
			Abl.Mode = RUNNING;
		} else {
			uint16_t tHeater = Out.Heater;
			tHeater += step;
			if (tHeater > end) tHeater = end;
			Out.Heater = (uint8_t)tHeater;
		}
		Abl.LastHeatTick = Abl.Tick;
	}

	if ((Abl.Tick - Abl.LastHeatTick) >= PROBE_PREHEAT_TIMOUT) {
		Abl.Mode = PRESET;
	}
}

void Running(void) {
	static uint8_t EnCnt;
	Abl.Mode = RUNNING;

	if (Abl.HeatState != PID) {
		Abl.HeatState = PID;
	}

	if (Abl.CjMode != cjNORMALV8) {
		ComCj(CJ125_INIT_REG1_MODE_NORMAL_V8);
		Abl.CjMode = cjNORMALV8;
	}

	if ((Abl.Tick - Abl.LastHeatTick) >= PROBE_PID_PERIOD) {
		if (Abl.HeatState == PID) {
			Out.Heater = (uint8_t)HeaterPid.step(In.UR, Abl.UROpt);
			Out.Led2 = HIGH;
		} else {
			Out.Heater = 0;
			Out.Led2 = LOW;
		}
		Abl.LastHeatTick = Abl.Tick;
	}

	if ((Abl.Tick - Abl.LastCjTick) >= LAMBDA_PERIOD) {
		Abl.CjState = ComCj(CJ125_DIAG_REG_REQUEST);

		if ((Abl.CjState & CJ125_DIAG_REG_STATUS_OK) != CJ125_DIAG_REG_STATUS_OK) {
			Abl.CjErrCnt++;
			if (Abl.CjErrCnt > CJ_ERR_CNT) {
				Abl.CjState = cjERROR;
				Abl.Mode = ERROR;
				Abl.CjErrCnt = 0;
			}
		} else {
			Abl.CjState = cjNORMALV8;
			Abl.CjErrCnt = 0;
		}

		if (Abl.Mode != ERROR) {
			Abl.Lambda = CalcLambda();
			int16_t LambdaLimit = constrain(Abl.Lambda, 68, 136);
			Out.Wbl = (uint8_t)VoltageTo8BitDac(LambdaToVoltage(LambdaLimit));
			Out.Dac1 = VoltageTo12BitDac(LambdaToVoltage(LambdaLimit));
		}

		if (In.EN == HIGH) {
			EnCnt++;
			if (EnCnt > 2) Abl.Mode = PRESET;
		} else {
			EnCnt = 0;
		}
		Abl.LastCjTick = Abl.Tick;
	}
}

void Error(void) {
	Abl.Lambda = 100;
	Out.Dac1 = VoltageTo12BitDac(LambdaToVoltage(100));
	Out.Wbl = VoltageTo8BitDac(LambdaToVoltage(100));
	Out.Heater = 0;

	if ((Abl.Tick - Abl.LastErrorTick) >= 500) {
		if (Abl.CjState == cjERROR) {
			Out.Led1 ^= 1;
			Out.Led2 ^= 1;
		}
		Abl.LastErrorTick = Abl.Tick;
	}

	if (In.EN == HIGH) {
		Abl.Mode = PRESET;
	}
}
