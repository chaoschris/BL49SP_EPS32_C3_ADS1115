#pragma once

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_ADS1X15.h>
#include <stdint.h>
#include <FastPID.h>

/* --- ESP32-C3 Pin-Zuordnung (an dein PCB / Pegelwandler anpassen!) --- */
#define CJ125_NSS_PIN             10
#define SPI_SCK_PIN               4
#define SPI_MISO_PIN              5
#define SPI_MOSI_PIN              6

#define I2C_SDA_PIN               8
#define I2C_SCL_PIN               9

#define LED_STATUS_POWER          7
#define LED_STATUS_HEATER         20
#define HEATER_OUTPUT_PIN         21
#define LAMBDA_PWM_OUTPUT_PIN     3
#define EN_INPUT_PIN              2

/* PWM-Konfiguration (LEDC) */
#define HEATER_PWM_FREQ           122
#define HEATER_PWM_RES_BITS       8
#define LAMBDA_PWM_FREQ           1000
#define LAMBDA_PWM_RES_BITS       8

/* ADS1115-Konfiguration */
#define ADS1115_ADDR              0x48
#define ADS_CH_USUP               0     // AIN0 (über Spannungsteiler!)
#define ADS_CH_UVREF              1     // AIN1
#define ADS_CH_UR                 2     // AIN2
#define ADS_CH_UA                 3     // AIN3

/* Beispiel für GAIN_ONE (±4.096 V -> 0.125 mV pro Digit) */
#define ADS_MV_PER_LSB            0.125f
#define ADS_CONV_TIMEOUT_US       3000UL

/* Define parameters */
#define START_CONF_CNT            10
#define CJ_OK_CONF_CNT            10

#define CJ_CALIBRATION_SAMPLES    10
#define CJ_CALIBRATION_PERIOD     150

#define CJ_PUMP_FACTOR            1000
#define CJ_PUMP_RES_SHUNT         61.9f

#define CJ_ERR_CNT                2
#define LAMBDA_PERIOD             17

/* An ADS1115-Rohwerte / Spannungsteiler anpassen */
#define UA_MIN_VALUE              500
#define UA_MAX_VALUE              25000
#define UR_MIN_VALUE              500
#define UR_MAX_VALUE              20000

#define USUP_MIN_ERR              10500
#define USUP_MAX_ERR              17000
#define USUP_MIN_OK               11000
#define USUP_MAX_OK               16500
#define USUP_ERR_CNT              3

#define PROBE_CONDENSATE_PERIOD   6000
#define PROBE_CONDENSATE_VOLT     1500
#define PROBE_CONDENSATE_LIMIT    34

#define PROBE_PREHEAT_PERIOD      1000
#define PROBE_PREHEAT_STEP        400
#define PROBE_PREHEAT_MAX         13000
#define PROBE_PREHEAT_TIMOUT      15000

#define PROBE_PID_PERIOD          10

#define DEBUG                     1

/* Define CJ125 registers */
#define CJ125_IDENT_REG_REQUEST        0x4800
#define CJ125_DIAG_REG_REQUEST         0x7800
#define CJ125_INIT_REG1_REQUEST        0x6C00
#define CJ125_INIT_REG2_REQUEST        0x7E00
#define CJ125_INIT_REG1_MODE_CALIBRATE 0x569D
#define CJ125_INIT_REG1_MODE_NORMAL_V8 0x5688
#define CJ125_INIT_REG1_MODE_NORMAL_V17 0x5689
#define CJ125_DIAG_REG_STATUS_OK       0x28FF
#define CJ125_DIAG_REG_STATUS_NOPOWER  0x2855
#define CJ125_DIAG_REG_STATUS_NOSENSOR 0x287F
#define CJ125_INIT_REG1_STATUS_0       0x2888
#define CJ125_INIT_REG1_STATUS_1       0x2889

/* Define DAC MCP4725 address */
#define DAC1_ADDR                 0x60
#define MCP4725_CMD_WRITEDAC      0x40
#define MCP4725_CMD_WRITEDACEEPROM 0x60

/* Lambda Outputs: 0.5V..4.5V entsprechen 0.68..1.36 Lambda (10..20 AFR Benzin) */
#define LambdaToVoltage(a) (((uint32_t)(a) * 5882UL / 100UL) - 3500UL)
#define VoltageTo8BitDac(a) ((uint32_t)(a) * 255UL / 5000UL)
#define VoltageTo12BitDac(a) ((uint32_t)(a) * 4095UL / 5000UL)

typedef enum {
	INVALID = 0,
	PRESET,
	START,
	CALIBRATION,
	IDLE,
	CONDENSATE,
	PREHEAT,
	PID,
	RUNNING,
	ERROR
} state;

typedef enum {
	cjINVALID,
	cjCALIBRATION,
	cjNORMALV8,
	cjNORMALV17,
	cjERROR,
} cjmode;

typedef enum {
	ADS_POLL_IDLE = 0,
	ADS_POLL_CONVERTING
} ads_poll_state_t;

typedef struct {
	uint8_t StartConfCnt;
	uint8_t CjConfCnt;
	uint8_t CjCalSamples;
	uint8_t CjCalPeriod;
	uint8_t CjErrCnt;
	uint8_t LambdaPeriod;
	uint8_t SupplErrCnt;
	uint16_t tCondensate;
	uint16_t tPreheat;
} tCfg;

typedef struct {
	uint8_t Mode;
	uint16_t Flags;
	uint32_t Tick;
	uint32_t LastHeatTick;
	uint32_t LastCjTick;
	uint32_t StartHeatTick;
	uint32_t LastSerialTick;
	uint32_t LastErrorTick;
	int16_t VoltageOffset;
	int16_t SupplyVoltage;
	uint8_t SupplyErrCnt;
	int16_t RefVoltage;
	uint16_t CjState;
	uint8_t CjMode;
	uint8_t CjErrCnt;
	uint16_t UAOpt;
	uint16_t UROpt;
	uint8_t HeatState;
	int16_t Lambda;
} tAbl;

typedef struct {
	int16_t UA;
	int16_t UR;
	int16_t USup;
	int16_t URef;
	uint8_t EN;
	uint8_t S1;
	uint8_t S2;
} tInputs;

typedef struct {
	uint8_t Heater;
	uint8_t Wbl;
	uint16_t Dac1;
	uint16_t Dac2;
	uint8_t Led1;
	uint8_t Led2;
} tOutputs;

typedef struct {
	int16_t IP;
	int16_t UR;
	int16_t UB;
} tCj125;

const static char ModeName[][15] = {
	{ "INVALID" },
	{ "PRESET" },
	{ "START" },
	{ "CALIBRATION" },
	{ "IDLE" },
	{ "CONDENSATION" },
	{ "PREHEAT" },
	{ "PID" },
	{ "RUNNING" },
	{ "ERROR" },
};

extern tCfg Cfg;
extern tAbl Abl;
extern tInputs In;
extern tOutputs Out;
extern tCj125 Cj;
extern FastPID HeaterPid;
extern Preferences prefs;
extern Adafruit_ADS1115 ads;

extern uint8_t AdsCurrentCh;
extern ads_poll_state_t AdsPollState;
extern uint32_t AdsConvStartUs;

extern void Preset(void);
extern void Start(void);
extern void Calibrate(void);
extern void Idle(void);
extern void Condensate(void);
extern void Preheat(void);
extern void Running(void);
extern void Error(void);
extern uint8_t CheckUBatt(void);

extern void Inputs(tInputs* In);
extern void Outputs(tOutputs* Out);
extern uint16_t ComCj(uint16_t data);
extern void ComDac(uint8_t addr, uint16_t data);

extern int16_t CalcLambda(void);
extern int16_t Interpolate(int16_t Ip);
