/*
 * IoPort.cpp
 *
 *  Created on: 30 Sep 2017
 *      Author: David
 */

#include "IoPorts.h"
#include <AnalogIn.h>
#include <AnalogOut.h>
#include <Interrupts.h>
#include <CAN/CanInterface.h>

#ifdef ATEIO
# include <Hardware/ATEIO/ExtendedAnalog.h>
#endif

#if defined(TOOL1LC) || SUPPORT_ADS131M02 || SUPPORT_INDUCTIVE_HEATER
# include <Platform/Platform.h>
#endif

#if SUPPORT_LDC1612
# include <CommandProcessing/ScanningSensorHandler.h>
#endif

#if SUPPORT_LP5817
# include <Platform/LedStatusControl.h>
#endif

#if SUPPORT_STRAIN_EFFECTOR
# include <InputMonitors/StrainEffector.h>
#endif

#if SUPPORT_INDUCTIVE_HEATER
# include <Platform/InductiveHeaterPort.h>
#endif

#if SUPPORT_OVERRIDE_STEP_PIN
# include <RepRapFirmware.h>
# include <Movement/Move.h>
#endif

// Members of class IoPort

PinUsedBy IoPort::portUsedBy[NumPins];
int8_t IoPort::logicalPinModes[NumPins];	// what mode each logical pin is set to - would ideally be class PinMode not int8_t

/*static*/ void IoPort::Init() noexcept
{
	for (PinUsedBy& p : portUsedBy)
	{
		p = PinUsedBy::notUsed;
	}
	for (int8_t& p : logicalPinModes)
	{
		p = PIN_MODE_NOT_CONFIGURED;
	}
}

IoPort::IoPort() noexcept : pin(NoPin), hardwareInvert(false), totalInvert(false), isSharedInput(false)
{
}

void IoPort::Release() noexcept
{
	if (IsValid() && !isSharedInput)
	{
		DetachInterrupt();
		ClearAnalogCallback();
		portUsedBy[pin] = PinUsedBy::notUsed;
		logicalPinModes[pin] = PIN_MODE_NOT_CONFIGURED;
	}
	pin = NoPin;
	hardwareInvert = totalInvert = false;
}

// Attach an interrupt to the pin. Nor permitted if we allocated the pin in shared input mode.
bool IoPort::AttachInterrupt(StandardCallbackFunction callback, InterruptMode mode, CallbackParameter param) const noexcept
{
	return IsValid() && !isSharedInput && AttachPinInterrupt(pin, callback, mode, param);
}

void IoPort::DetachInterrupt() const noexcept
{
	if (IsValid() && !isSharedInput)
	{
		DetachPinInterrupt(pin);
	}
}

bool IoPort::SetAnalogCallback(AnalogInCallbackFunction fn, CallbackParameter cbp, uint32_t ticksPerCall) noexcept
{
	return IsValid()
			&& !isSharedInput
			&& AnalogIn::SetCallback(PinToAdcChannel(pin), fn, cbp, ticksPerCall);
}

void IoPort::ClearAnalogCallback() noexcept
{
	(void)SetAnalogCallback(nullptr, CallbackParameter(), 1);
}

// Set the specified pin mode returning true if successful
bool IoPort::SetMode(PinAccess access) noexcept
{
	if (!IsValid())
	{
		return false;
	}

#ifdef ATEIO
	// Check for extended analog pins
	if (pin >= NumRealPins)
	{
		return access == PinAccess::readAnalog;
	}
#endif

#if SUPPORT_STRAIN_EFFECTOR
	// The strain effector is a virtual pin that is always enabled and can only be used as a digital input
	if (IsStrainEffector())
	{
		return access == PinAccess::read;
	}
#endif

	// Check that the pin mode has been defined suitably
	PinMode desiredMode;
	switch (access)
	{
	case PinAccess::write0:
		desiredMode = (totalInvert) ? OUTPUT_HIGH : OUTPUT_LOW;
		break;

	case PinAccess::write1:
		desiredMode = (totalInvert) ? OUTPUT_LOW : OUTPUT_HIGH;
		break;

	case PinAccess::pwm:
	case PinAccess::servo:
		desiredMode = (totalInvert) ? OUTPUT_PWM_HIGH : OUTPUT_PWM_LOW;
		break;

	case PinAccess::readAnalog:
		desiredMode = AIN;
		break;

	case PinAccess::readWithPullup_InternalUseOnly:
		desiredMode = INPUT_PULLUP;
		break;

	case PinAccess::read:
	case PinAccess::readNoDebounce:
	default:
		desiredMode = INPUT;
		break;
	}

	if (logicalPinModes[pin] != (int8_t)desiredMode)
	{
		const AnalogChannelNumber chan = PinToAdcChannel(pin);
#if SUPPORT_LDC1612
		if (chan == AdcInput::ldc1612 && access == PinAccess::readAnalog)
		{
			// nothing needed here
		}
		else
#endif
#if SUPPORT_ADS131M02
			if (chan == AdcInput::ads131m02 && access == PinAccess::readAnalog)
			{
				// nothing needed here
			}
			else
#endif
		{
			if (chan != AdcInput::none)
			{
				if (access == PinAccess::readAnalog)
				{
					IoPort::SetPinMode(pin, AIN);		// SAME70 errata says we must disable the pullup resistor before enabling the AFEC channel
					AnalogInEnableChannel(chan, true);
					logicalPinModes[pin] = (int8_t)desiredMode;
					return true;
				}
				else
				{
					AnalogInEnableChannel(chan, false);
				}
			}
			else if (access == PinAccess::readAnalog)
			{
				return false;
			}
			IoPort::SetPinMode(pin, desiredMode, access == PinAccess::read);		// enable debounce if an external input
		}
		logicalPinModes[pin] = (int8_t)desiredMode;
	}
	return true;
}

void IoPort::WriteDigital(bool high) const noexcept
{
	if (IsValid())
	{
		WriteDigital(pin, (totalInvert) ? !high : high);
	}
}

bool IoPort::ReadDigital() const noexcept
{
	if (IsValid())
	{
#if SUPPORT_STRAIN_EFFECTOR
		if (IsStrainEffector())
		{
			return StrainEffector::IsTriggered();
		}
#endif
		const bool b = ReadPin(pin);
		return (totalInvert) ? !b : b;
	}
	return false;
}

int32_t IoPort::ReadAnalog() const noexcept
{
	if (IsValid())
	{
		const AdcInput chan = PinTable[pin].adc;
#if SUPPORT_LDC1612
		if (chan == AdcInput::ldc1612)
		{
			return ScanningSensorHandler::GetReading();
		}
#endif
#if SUPPORT_ADS131M02
		if (chan == AdcInput::ads131m02)
		{
			ADS131M02 *const loadCellAdc = Platform::GetLoadCellAdc();
			return (loadCellAdc == nullptr) ? std::numeric_limits<int32_t>::min()
				: (totalInvert) ? -(loadCellAdc->GetLatestData())
					: loadCellAdc->GetLatestData();
		}
#endif
		if (chan != AdcInput::none)
		{
			const uint32_t val =
#ifdef ATEIO
			(IsExtendedAnalogPin(pin))
				? ExtendedAnalog::AnalogIn(GetInputNumber(chan)) :
#endif
				AnalogIn::ReadChannel(chan);
			return (totalInvert) ? ((1u << AnalogIn::AdcBits) - 1) - val : val;
		}
	}
	return 0;
}

// Try to assign ports, returning the number of ports successfully assigned
/*static*/ size_t IoPort::AssignPorts(const char* pinNames, const StringRef& reply, PinUsedBy neededFor, size_t numPorts, IoPort* const ports[], const PinAccess access[]) noexcept
{
	// Release any existing assignments
	for (size_t i = 0; i < numPorts; ++i)
	{
		ports[i]->Release();
	}

	// Parse the string into individual port names
	size_t index = 0;
	for (size_t i = 0; i < numPorts; ++i)
	{
		// Get the next port name
		String<StringLength50> pn;
		char c;
		while ((c = pinNames[index]) != 0 && c != '+')
		{
			pn.cat(c);
			++index;
		}

		// Try to allocate the port
		if (!ports[i]->Allocate(pn.c_str(), reply, neededFor, access[i]))
		{
			for (size_t j = 0; j < i; ++j)
			{
				ports[j]->Release();
			}
			return 0;
		}

		if (c != '+')
		{
			return i + 1;
		}
		++index;					// skip the "+"
	}
	return numPorts;
}

// Allocate the specified logical pin, returning true if successful
bool IoPort::Allocate(const char *pn, const StringRef& reply, PinUsedBy neededFor, PinAccess access) noexcept
{
	Release();

	bool inverted = false;
	alternateConfig = false;
	for (;;)
	{
		if (*pn == '!')
		{
			inverted = !inverted;
		}
		else if (*pn == '^')
		{
			if (access == PinAccess::read)
			{
				access = PinAccess::readWithPullup_InternalUseOnly;
			}
		}
		else if (*pn == '*')
		{
			alternateConfig = true;
		}
		else
		{
			break;
		}
		++pn;
	}

	const char *const fullPinName = pn;			// the full pin name less the inversion and pullup flags

	Pin lp;
	bool hwInvert, pullupAlways;
	if (!LookupPinName(pn, lp, hwInvert, pullupAlways))
	{
		reply.printf("Unknown pin name '%s'", fullPinName);
		return false;
	}

	if (lp != NoPin)					// if not assigning "nil"
	{
		bool doSetMode = true;
		if (portUsedBy[lp] == PinUsedBy::notUsed || (portUsedBy[lp] == PinUsedBy::temporaryInput && neededFor != PinUsedBy::temporaryInput))
		{
			portUsedBy[lp] = neededFor;
		}
		else
		{
			const PinMode pm = (PinMode)logicalPinModes[lp];
			if (   neededFor != PinUsedBy::temporaryInput
				|| (pm != INPUT && pm != INPUT_PULLUP)
			   )
			{
				reply.printf("Pin %u.%s is not free", CanInterface::GetCanAddress(), fullPinName);
				return false;
			}
			doSetMode = false;
		}
		pin = lp;
		hardwareInvert = hwInvert;
		isSharedInput = (neededFor == PinUsedBy::temporaryInput);
		SetInvert(inverted);

		if (pullupAlways && access == PinAccess::read)
		{
			access = PinAccess::readWithPullup_InternalUseOnly;
		}
		if (doSetMode && !SetMode(access))
		{
			reply.printf("Pin '%s' does not support mode %s", fullPinName, TranslatePinAccess(access));
			Release();
			return false;
		}
	}

	return true;
}

bool IoPort::GetInvert() const noexcept
{
	return (hardwareInvert) ? !totalInvert : totalInvert;
}

void IoPort::SetInvert(bool pInvert) noexcept
{
	totalInvert = (hardwareInvert) ? !pInvert : pInvert;
}

void IoPort::ToggleInvert(bool pInvert) noexcept
{
	if (pInvert)
	{
		totalInvert = !totalInvert;
	}
}

void IoPort::AppendBasicDetails(const StringRef& str) const noexcept
{
	if (IsValid())
	{
		str.catf(" pin ");
		AppendPinName(str);
#if SUPPORT_INDUCTIVE_HEATER
		if (!IsInductiveHeaterPort())
#endif
		{
			if (logicalPinModes[pin] == INPUT_PULLUP)
			{
				str.cat(", pullup enabled");
			}
			else if (logicalPinModes[pin] == INPUT)
			{
				str.cat(", pullup disabled");
			}
		}
	}
	else
	{
		str.cat(" has no pin");
	}
}

// Append the names of the pin to a string, picking only those that have the correct hardware invert status
void IoPort::AppendPinName(const StringRef& str, bool includeBoardAddress) const noexcept
{
	if (IsValid())
	{
		if (GetInvert())
		{
			str.cat('!');
		}
		const size_t insertPoint = str.strlen();
		const char *pn = PinTable[pin].pinNames;
		unsigned int numPrinted = 0;
		do
		{
			bool inverted = (*pn == '!');
			if (inverted)
			{
				++pn;
			}
			if (hardwareInvert)
			{
				inverted = !inverted;
			}
			if (inverted)
			{
				// skip this one
				while (*pn != 0 && *pn != ',')
				{
					++pn;
				}
			}
			else
			{
				// Include this one
				if (numPrinted != 0)
				{
					str.cat(',');
				}
				else if (includeBoardAddress)
				{
					str.catf("%u.", CanInterface::GetCanAddress());
				}
				++numPrinted;
				while (*pn != 0 && *pn != ',')
				{
					str.cat(*pn);
					++pn;
				}
			}

		} while (*pn++ == ',');

		if (numPrinted > 1)
		{
			str.Insert(insertPoint, '(');
			str.cat(')');
		}
	}
	else
	{
		str.cat(NoPinName);
	}
}

/*static*/ void IoPort::AppendPinNames(const StringRef& str, size_t numPorts, IoPort * const ports[]) noexcept
{
	for (size_t i = 0; i < numPorts; ++i)
	{
		if (ports[i]->IsValid())
		{
			if (i != 0)
			{
				str.cat('+');
			}
			ports[i]->AppendPinName(str);
		}
		else
		{
			if (i == 0)
			{
				str.cat("nil");
			}
			break;
		}
	}
}

// Function to look up a pin name pass back the corresponding index into the pin table
// On this platform, the mapping from pin names to pins is fixed, so this is a simple lookup
/*static*/ bool IoPort::LookupPinName(const char*pn, Pin& returnedPin, bool& hardwareInverted, bool& pullupAlways) noexcept
{
	if (StringEqualsIgnoreCase(pn, NoPinName))
	{
		returnedPin = NoPin;
		hardwareInverted = false;
		return true;
	}

	for (size_t lp = 0; lp < ARRAY_SIZE(PinTable); ++lp)
	{
#ifdef TOOL1LC
		// Pin io3.in aka PA1 is not available in board version 1.0 and earlier
		if (Platform::GetBoardVariant() == 0 && lp == PortAPin(1)) { continue; }
#endif
		const char *q = PinTable[lp].pinNames;
		if (q == nullptr)
		{
			continue;
		}
		while (*q != 0)
		{
			// Try the next alias in the list of names for this pin
			bool hwInverted = false, pullAlways = false;
			for (;;)
			{
				if (*q == '!')
				{
					hwInverted = true;
				}
				else if (*q == '^')
				{
					pullAlways = true;
				}
				else
				{
					break;
				}
				++q;
			}
			const char *p = pn;
			while (*q != ',' && *q != 0 && *p == *q)
			{
				++p;
				++q;
			}
			if (*p == 0 && (*q == 0 || *q == ','))
			{
				// Found a match
				returnedPin = (Pin)lp;
				hardwareInverted = hwInverted;
				pullupAlways = pullAlways;
				return true;
			}

			// Skip to the start of the next alias
			while (*q != 0 && *q != ',')
			{
				++q;
			}
			if (*q == ',')
			{
				++q;
			}
		}
	}
	return false;
}

/*static*/ const char* IoPort::TranslatePinAccess(PinAccess access) noexcept
{
	switch (access)
	{
	case PinAccess::read:			return "digital read";
	case PinAccess::readWithPullup_InternalUseOnly:	return "digital read (pullup resistor enabled)";
	case PinAccess::readNoDebounce:	return "digital read (no debouncing)";
	case PinAccess::readAnalog:		return "analog read";
	case PinAccess::write0:			return "write (initially low)";
	case PinAccess::write1:			return "write (initially high)";
	case PinAccess::pwm:			return "write PWM";
	case PinAccess::servo:			return "servo write";
	default:						return "[unknown]";
	}
}

// Low level pin access functions

// Find the ADC channel associated with a pin
/*static*/ AdcInput IoPort::PinToAdcInput(Pin p, bool useAlternateAdc) noexcept
{
	return (p >= ARRAY_SIZE(PinTable)) ? AdcInput::none
#if SAMC21
			: (useAlternateAdc) ? PinTable[p].sdadc
#endif
				: PinTable[p].adc;
}

/*static*/ bool IoPort::ReadPin(Pin p)
{
	return (p != NoPin) && digitalRead(p);
}

/*static*/ void IoPort::WriteDigital(Pin p, bool high) noexcept
{
	if (p != NoPin)
	{
		digitalWrite(p, high);
	}
}

/*static*/ void IoPort::WriteAnalog(Pin p, float pwm, uint16_t frequency) noexcept
{
	AnalogOut::Write(p, pwm, frequency);
}

// Members of class PwmPort
PwmPort::PwmPort() noexcept
{
	frequency = DefaultPinWritePwmFreq;
}

// Append the frequency if the port is valid
void PwmPort::AppendFrequency(const StringRef& str) const noexcept
{
	if (IsValid()
#if SUPPORT_INDUCTIVE_HEATER
		&& !IsInductiveHeaterPort()
#endif
	   )
	{
		str.catf(" frequency %uHz", frequency);
	}
}

void PwmPort::AppendFullDetails(const StringRef& str) const noexcept
{
	AppendBasicDetails(str);
	AppendFrequency(str);
}

void PwmPort::WriteAnalog(float pwm) const noexcept
{
	if (pin == NoPin)
	{
		return;
	}

#if SUPPORT_OVERRIDE_STEP_PIN
	if (pin == OverrideStepPin)
	{
		if (pwm > 0)
		{
			moveInstance->DisableStepPins();
			for (size_t i = 0; i < NumDrivers; i++)
			{
				fastDigitalWriteHigh(StepPins[i]);
# if DIFFERENTIAL_STEPPER_OUTPUTS
				fastDigitalWriteLow(InvertedStepPins[i]);
# endif
			}
		}
		else
		{
			for (size_t i = 0; i < NumDrivers; i++)
			{
				fastDigitalWriteLow(StepPins[i]);
# if DIFFERENTIAL_STEPPER_OUTPUTS
				fastDigitalWriteHigh(InvertedStepPins[i]);
# endif
			}
			moveInstance->EnableStepPins();
		}
		return;
	}
#endif

#if SUPPORT_INDUCTIVE_HEATER
	if (IsInductiveHeaterPort())
	{
		Platform::GetInductiveHeater().SetPwm(pwm);
		return;
	}
#endif
#if SUPPORT_LP5817
	if (pin == LP5817Pin)
	{
		LedStatusControl *const ledDriver = Platform::GetStatusLedControl();
		if (ledDriver != nullptr)
		{
			const uint32_t val = lrintf(std::ldexpf(pwm, 24));
			ledDriver->SetTestColour(val);
		}
	}
#endif

	IoPort::WriteAnalog(pin, ((totalInvert) ? 1.0 - pwm : pwm), frequency);
}

// End
