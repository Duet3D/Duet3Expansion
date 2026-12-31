/*
 * TOOL1SE.h
 *
 *  Created on: 31 Dec 2026
 *      Author: David
 *
 *  Configuration for the Effector Tool Board, which combines a tool board with a Smart Effector
 */

#ifndef SRC_CONFIG_TOOL1SE_H_
#define SRC_CONFIG_TOOL1SE_H_

#define BOARD_TYPE_NAME		"TOOL1SE"
#define BOOTLOADER_NAME		"SAME5x"

// General features
#define HAS_VREF_MONITOR		1
#define HAS_VOLTAGE_MONITOR		1
#define HAS_12V_MONITOR			0
#define HAS_CPU_TEMP_SENSOR		1
#define HAS_ADDRESS_SWITCHES	0
#define HAS_BUTTONS				0
#define HAS_BOARD_THERMISTOR	1

// Drivers configuration
#define SUPPORT_DRIVERS			1
#define HAS_SMART_DRIVERS		1
#define HAS_STALL_DETECT		1
#define SINGLE_DRIVER			1
#define SUPPORT_SLOW_DRIVERS	0
#define DEDICATED_STEP_TIMER	1
#define SUPPORT_INPUT_SHAPING	1

#define ACTIVE_HIGH_STEP		1		// 1 = active high, 0 = active low
#define ACTIVE_HIGH_DIR			1		// 1 = active high, 0 = active low

#define SUPPORT_TMC51xx			0
#define SUPPORT_TMC2660			0
#define SUPPORT_TMC22xx			0
#define SUPPORT_TMC2208			0
#define SUPPORT_TMC2209			0
#define SUPPORT_TMC2240_SPI		1

constexpr size_t NumDrivers = 1;
constexpr size_t MaxSmartDrivers = 1;

// DMA channel assignments
constexpr DmaChannel DmacChanTmcTx = 0;
constexpr DmaChannel DmacChanTmcRx = 1;
constexpr DmaChannel DmacChanLedTx = 2;

constexpr unsigned int NumDmaChannelsUsed = 3;			// must be at least the number of channels used, may be larger. Max 12 on the SAME5x.

constexpr DmaPriority DmacPrioTmcTx = 0;
constexpr DmaPriority DmacPrioTmcRx = 3;
constexpr DmaPriority DmacPrioLed = 1;

// Interrupt priorities, lower means higher priority. 0-2 can't make RTOS calls.
const NvicPriority NvicPriorityStep = 3;				// step interrupt is next highest, it can preempt most other interrupts
const NvicPriority NvicPriorityDmac = 3;				// priority for DMA complete interrupts
const NvicPriority NvicPriorityUart = 3;				// serial driver makes RTOS calls
const NvicPriority NvicPriorityI2C = 3;
const NvicPriority NvicPriorityPins = 3;				// priority for GPIO pin interrupts
const NvicPriority NvicPriorityCan = 4;
const NvicPriority NvicPriorityAdc = 5;

// Stepper driver configuration
constexpr Pin GlobalTmcEnablePin = PortAPin(0);

constexpr Pin GlobalTmcCSPin = PortAPin(24);

// The TMC2240 is controlled over SPI using SERCOM1 with MOSI on pad 0, SCLK on pad 1 and MISO on pad 2
#define TMC_USES_SERCOM			1
#define TMC_SERCOM_MISO_PAD		2											// TMC51xx.cpp assumes pad 3 if we don't define this

constexpr uint8_t TmcSercomNumber = 1;
Sercom * const SERCOM_TMC = SERCOM1;

constexpr Pin TMCMosiPin = PortAPin(16);
constexpr Pin TMCSclkPin = PortAPin(17);
constexpr Pin TMCMisoPin = PortAPin(18);
constexpr GpioPinFunction TMCSpiPinsPeriphMode = GpioPinFunction::C;

constexpr uint32_t Tmc2240CurrentRange = 0x01;								// which current range we set the TMC2240 to (2A)
constexpr uint32_t Tmc2240SlopeControl = 0x01;								// which slope control we set the TMC2240 to (200V/us)
constexpr float Tmc2240Rref = 15.0;											// TMC2240 reference resistor in Kohms
constexpr float DriverFullScaleCurrent = 24000/Tmc2240Rref;					// in mA, assuming we set the range bits in the DRV_CONF register to 0x01
constexpr float DriverCsMultiplier = 32.0/DriverFullScaleCurrent;			// with RRef = 15K this works out as 1.6A so this is the maximum current we can ask for

constexpr float MaxMotorCurrent = DriverFullScaleCurrent;

constexpr uint32_t DefaultStandstillCurrentPercent = 75;

PortGroup * const StepPio = &(PORT->Group[1]);								// the PIO that all the step pins are on
constexpr Pin StepPins[NumDrivers] = { PortBPin(23) };
constexpr Pin DirectionPins[NumDrivers] = { PortAPin(25) };
constexpr Pin DriverDiagPins[NumDrivers] = { PortAPin(21) };

#define SUPPORT_THERMISTORS		1
#define SUPPORT_SPI_SENSORS		0
#define SUPPORT_LDC1612			0											// no LDC1612 on this board, and no clock output or interrupt input for an external one
#define SUPPORT_AS5601			1											// support direct-connected magnetic filament monitor encoder chip
#define SUPPORT_TCA6408A		1											// support button and LEDs on filament monitor via TCA6408A chip
#define SUPPORT_STRAIN_EFFECTOR	1											// support Smart Effector strain gauge
#define SUPPORT_DMA_NEOPIXEL	1
#define NEOPIXEL_USES_QSPI		1											// Neopixel output is QSPI data 0

#define NUM_I2C_CHANNELS		1
#define SUPPORT_LIS3DH			1

#define NUM_SHARED_SPI			0
#define NUM_SERIAL_PORTS		0

#define USE_MPU					0
#define USE_CACHE				1

constexpr CanParameters CanParams =
{
	.instanceNumber = 0,
	.txPin = PortAPin(22),
	.rxPin = PortAPin(23),
	.pinsFunction = GpioPinFunction::I
};

constexpr size_t MaxPortsPerHeater = 1;

// The board temperature thermistor is handled separately from the user thermistor inputs, but it is fed from the same Vref through its own series resistor
constexpr size_t NumThermistorInputs = 2;
constexpr float DefaultThermistorSeriesR = 2200.0;

constexpr float VrefTopResistor = 22.0;
constexpr float MinThermistorsLoadR = DefaultThermistorSeriesR / (NumThermistorInputs + 1);		// add 1 for the board thermistor
constexpr float MinVrefLoadR = MinThermistorsLoadR * 4700.0/(MinThermistorsLoadR + 4700.0);

constexpr Pin VrefPin = PortAPin(6);
constexpr Pin VssaPin = PortAPin(5);

constexpr Pin BoardTypePin = PortAPin(3);

// Diagnostic LEDs
constexpr Pin LedPins[] = { PortAPin(30), PortAPin(31) };
constexpr bool LedActiveHigh = false;

constexpr Pin VinMonitorPin = PortAPin(2);
constexpr float VinDividerRatio = (100.0 + 10.0)/10.0;
constexpr float VinMonitorVoltageRange = VinDividerRatio * 3.3;

constexpr Pin TempSensePins[NumThermistorInputs] = { PortAPin(4), PortAPin(7) };

// Board thermistor TH120 is Murata NCU15XH103F6SRC. See TOOLINDX.h for the derivation of the parameters for this series.
constexpr Pin BoardThermistorPin = PortAPin(11);
constexpr float BoardThermistorSeriesR = 2200.0;
constexpr float BoardThermistorR25 = 10000;
constexpr float BoardThermistorBeta = 3425.0;
constexpr float BoardThermistorShC = 1.68e-7;

#if NUM_I2C_CHANNELS != 0

// I2C using pins PA12,13
constexpr I2cParameters I2C0Params =
{
	.sercomNumber = 2,
	.sclPin = PortAPin(13),
	.sdaPin = PortAPin(12),
	.pinFunction = GpioPinFunction::C,
	.irqPriority = NvicPriorityI2C,
	.rxDmaChannel = NoDmaChannel
};

#endif

#if SUPPORT_LIS3DH												// we actually use a LIS2DW12
#  define ACCELEROMETER_USES_SPI			(0)				// accelerometer is connected via I2C
constexpr unsigned int Lis_I2CChannel = 0;
constexpr Pin Lis3dhInt1Pin = PortAPin(27);
#endif

#if SUPPORT_AS5601
constexpr uint16_t AS5601_I2CAddress = 0x36;				// I2C address of the AS5601
#endif

#if SUPPORT_TCA6408A
constexpr uint16_t TCA6408A_I2CAddress = 0x20;				// I2C address of the TCA6408A (ADDR pin is tied to ground)
#endif

#if SUPPORT_STRAIN_EFFECTOR
// Nothing else on this board uses ADC1. If we used it for other inputs too then the strain gauge would be read less often.
constexpr Pin StrainSignalPin = PortBPin(8);				// strain gauge amplifier output
constexpr Pin StrainFilteredPin = PortBPin(9);				// strain gauge amplifier output via the slow filter
constexpr Pin StrainLedPin = PortBPin(11);					// comms LED, active high, used to report the self test result and nozzle contact
#endif

constexpr Pin NeopixelOutPin = PortAPin(8);
constexpr GpioPinFunction NeopixelOutPinFunction = GpioPinFunction::H;

const auto sercom5dpad0 = SercomIo::sercom5d + SercomIo::pad0;
const auto sercom5dpad1 = SercomIo::sercom5d + SercomIo::pad1;

// Table of pin functions that we are allowed to use
constexpr PinDescription PinTable[] =
{
	//	TC					TCC					ADC					SERCOM in			SERCOM out	  Exint PinName
	// Port A
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA00 driver ENN
	{ TcOutput::tc2_1,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	"out1"			},	// PA01 OUT1 print fan
	{ TcOutput::none,	TccOutput::none,	AdcInput::adc0_0,	SercomIo::none,		SercomIo::none,		Nx,	"ate.vin"		},	// PA02 VIN monitor
	{ TcOutput::none,	TccOutput::none,	AdcInput::adc0_1,	SercomIo::none,		SercomIo::none,		Nx, nullptr			},	// PA03 board type
	{ TcOutput::none,	TccOutput::none,	AdcInput::adc0_4,	SercomIo::none,		SercomIo::none,		Nx,	"temp0"			},	// PA04 TEMP0 hot end thermistor
	{ TcOutput::none,	TccOutput::none,	AdcInput::adc0_5,	SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA05 VSSA monitor
	{ TcOutput::none,	TccOutput::none,	AdcInput::adc0_6,	SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA06 VRefMon
	{ TcOutput::none,	TccOutput::none,	AdcInput::adc0_7,	SercomIo::none,		SercomIo::none,		Nx,	"temp1"			},	// PA07 TEMP1
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	"led"			},	// PA08 Neopixel out (QSPI D0)
	{ TcOutput::none,	TccOutput::none,	AdcInput::adc0_9,	SercomIo::none,		SercomIo::none,		9,	"io1.in"		},	// PA09 IO1 in
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		10,	"out1.tach"		},	// PA10 OUT1 tacho
	{ TcOutput::none,	TccOutput::none,	AdcInput::adc0_11,	SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA11 board thermistor
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA12 I2C SDA
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA13 I2C SCL
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA14 crystal
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA15 crystal
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA16 driver SPI MOSI
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA17 driver SPI SCLK
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA18 driver SPI MISO
	{ TcOutput::tc3_1,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	"illum"			},	// PA19 illumination LEDs
	{ TcOutput::none,	TccOutput::tcc1_4F,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	"out2"			},	// PA20 OUT2 hot end fan
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		5,	"ate.d0.diag"	},	// PA21 driver DIAG
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA22 CAN0 Tx
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA23 CAN0 Rx
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA24 driver SPI CSN
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	"ate.d0.dir"	},	// PA25 driver DIR and reset jumper
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA26 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		11,	nullptr			},	// PA27 accelerometer interrupt
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA28 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA29 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA30 swclk and LED0
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PA31 swdio and LED1

	// Port B
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB00 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB01 not on chip
	{ TcOutput::none,	TccOutput::tcc2_2F,	AdcInput::none,		SercomIo::none,		sercom5dpad0,		Nx, "io0.out"		},	// PB02 IO0 out, UART available
	{ TcOutput::none,	TccOutput::none,	AdcInput::adc0_15,	sercom5dpad1,		SercomIo::none,		3,	"io0.in"		},	// PB03 IO0 in, UART available
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB04 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB05 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB06 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB07 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::adc1_0,	SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB08 strain gauge amplifier output
	{ TcOutput::none,	TccOutput::none,	AdcInput::adc1_1,	SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB09 strain gauge amplifier output via slow filter
	{ TcOutput::none,	TccOutput::tcc0_4F,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	"out0"			},	// PB10 OUT0 hot end heater
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB11 comms LED, active high, controlled by the strain gauge code
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB12 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB13 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB14 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB15 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB16 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB17 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB18 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB19 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB20 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	nullptr			},	// PB21 not on chip
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		6,	"out2.tach"		},	// PB22 OUT2 tacho
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	"ate.d0.step"	},	// PB23 driver STEP

	// Virtual pins
#if SUPPORT_LIS3DH
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	"i2c.lis,i2c.lis3dh,i2c.lis3dsh,i2c.lis2dw"	},	// LIS3 sensor connected via I2C
#endif
#if SUPPORT_AS5601
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	"i2c.mfm"		},	// AS5601+TCA6408A filament monitor connected via I2C
#endif
#if SUPPORT_TCA6408A
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	"i2c.mfm.button" },	// AS5601+TCA6408A filament monitor connected via I2C
#endif
#if SUPPORT_STRAIN_EFFECTOR
	{ TcOutput::none,	TccOutput::none,	AdcInput::none,		SercomIo::none,		SercomIo::none,		Nx,	"strain"		},	// strain gauge contact detection, uses PB08 and PB09
#endif
};

constexpr size_t NumPins = ARRAY_SIZE(PinTable);
constexpr size_t NumRealPins = 32 + 24;			// 32 pins on port A (some missing), 24 on port B (many missing)
constexpr size_t NumVirtualPins = SUPPORT_LIS3DH + SUPPORT_AS5601 + SUPPORT_TCA6408A + SUPPORT_STRAIN_EFFECTOR;

static_assert(NumPins == NumRealPins + NumVirtualPins);

#if SUPPORT_LIS3DH
constexpr Pin LisPinNumber = NumRealPins;
#endif

#if SUPPORT_AS5601
constexpr Pin MfmPin = NumRealPins + SUPPORT_LIS3DH;				// pin number when the user selects magnetic filament monitor on I2C bus
#endif

#if SUPPORT_TCA6408A
constexpr Pin MfmButtonPin = NumRealPins + SUPPORT_LIS3DH + SUPPORT_AS5601;	// pin number when the user selects magnetic filament monitor button on I2C bus
#endif

#if SUPPORT_STRAIN_EFFECTOR
constexpr Pin StrainEffectorPin = NumRealPins + SUPPORT_LIS3DH + SUPPORT_AS5601 + SUPPORT_TCA6408A;	// pin number when the user selects the strain effector
#endif

// Timer/counter used to generate step pulses and other sub-millisecond timings
TcCount32 * const StepTc = &(TC0->COUNT32);
constexpr IRQn StepTcIRQn = TC0_IRQn;
constexpr unsigned int StepTcNumber = 0;
#define STEP_TC_HANDLER			TC0_Handler

// Available UART ports
#define NUM_ASYNC_PORTS		0

#endif /* SRC_CONFIG_TOOL1SE_H_ */
