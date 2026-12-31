/*
 * StrainEffector.cpp
 *
 *  Created on: 31 Dec 2026
 *      Author: David
 *
 *  This does the job that the ATtiny44A does on the Smart Effector version 4, using the same algorithm and the same default sensitivity.
 *
 *  The amplifier output goes to one ADC input directly and to another one through a slow RC filter. The ATtiny measures the difference between them
 *  using a differential ADC input with x20 gain, and sums the last 16 readings which takes about 0.83ms. We measure the two inputs separately, because
 *  AnalogIn supports only single-ended inputs without gain. AnalogIn averages 64 conversions per reading, so we get 16-bit results without needing the gain,
 *  and it takes about 0.8ms to read both inputs so we don't need to do any more averaging.
 *
 *  We detect contact when the difference exceeds its own rolling average by at least the threshold. We continue to indicate contact until 100ms after
 *  the last time that the threshold was reached.
 *
 *  Before we start detecting contact we wait for the amplifier to stabilise and then check that the bridge output voltage is in range. We report the result
 *  by flashing the LED using the same codes as the Smart Effector. If the test fails then we repeat it until it passes. Unlike the Smart Effector,
 *  we report that the probe is triggered until the test has passed, so that the main board will refuse to start a probing move.
 *  After the test has passed the LED indicates contact. The Smart Effector also checks its supply voltage, but on this board the bridge supply isn't connected to the MCU.
 *  If the bridge supply is wrong then the bridge output will be wrong too.
 */

#include "StrainEffector.h"

#if SUPPORT_STRAIN_EFFECTOR

#include "InputMonitor.h"
#include <AnalogIn.h>
#include <Hardware/IoPorts.h>

namespace StrainEffector
{
	constexpr float MillivoltsPerCount = 3300.0/(1 << AnalogIn::AdcBits);

	// The Smart Effector sensitivity is the number of millivolts by which the signal must exceed the average, assuming that the ADC gain is 6.
	// The actual ADC gain is 20, but the differential ADC result has only half as many counts per volt as a single-ended result.
	// So each unit of sensitivity is 6/(20/2) = 0.6mV at the amplifier output.
	constexpr float MillivoltsPerSensitivityUnit = 0.6;
	constexpr float DefaultSensitivity = 51.0;				// the Smart Effector uses 51, which corresponds to programming a value of 50
	constexpr float CountsPerSensitivityUnit = MillivoltsPerSensitivityUnit/MillivoltsPerCount;
	constexpr int32_t TriggerThreshold = (int32_t)(DefaultSensitivity * CountsPerSensitivityUnit + 0.5);

	constexpr uint32_t StartupMillis = 3000;				// how long we allow for the supply and the amplifier to stabilise
	constexpr uint32_t TriggerHoldMillis = 100;				// how long we continue to indicate contact after the signal falls below the threshold

	// Time constant of the rolling average as a power of 2 readings. With one reading about every 0.8ms this gives about 0.2 seconds, the same as the Smart Effector.
	constexpr unsigned int AverageShift = 8;

	// The amplifier has unity gain at DC, so its average output is the bridge output, which should be close to half the 2.8V bridge supply.
	// The Smart Effector allows 8% imbalance between the bridge resistances in normal use, which changes the bridge output by 4% of the supply voltage.
	// It has a tighter limit for the first test after manufacture, but we have no record of whether the board has been tested before.
	constexpr float BridgeSupplyMillivolts = 2800.0;
	constexpr float NominalBridgeMillivolts = BridgeSupplyMillivolts/2;
	constexpr float MaxBridgeErrorMillivolts = BridgeSupplyMillivolts * 0.04;

	constexpr int32_t MinBridgeReading = (int32_t)((NominalBridgeMillivolts - MaxBridgeErrorMillivolts)/MillivoltsPerCount);
	constexpr int32_t MaxBridgeReading = (int32_t)((NominalBridgeMillivolts + MaxBridgeErrorMillivolts)/MillivoltsPerCount);
	constexpr unsigned int SelfTestReadingsAveraged = 16;

	constexpr uint32_t LedFlashMillis = 250;				// the LED on time and off time when flashing a code

	enum class State : uint8_t
	{
		settling,											// waiting for the amplifier to stabilise
		testing,											// accumulating readings for the self test
		reportingFailure,									// flashing the failure code, after which we try again
		running
	};

	// Self test results. The values are the number of LED flashes and are the same as for the Smart Effector.
	enum class SelfTestResult : uint8_t
	{
		notDone = 0,
		ok = 2,												// 2 flashes means OK with standard sensitivity
		bridgeOutputTooLow = 6,
		bridgeOutputTooHigh = 7
	};

	// Variables used only by the AnalogIn task after initialisation
	static State state = State::settling;
	static uint32_t whenStateEntered;
	static int32_t selfTestSum;
	static unsigned int numSelfTestReadings;
	static uint32_t whenFlashingStarted;
	static uint32_t numFlashesWanted = 0;					// how many times we are flashing the LED, or zero if we are not flashing it
	static int32_t signalReading = 0;						// latest reading of the amplifier output
	static int32_t averageAccumulator = 0;					// rolling average of the difference scaled by 2^AverageShift
	static uint32_t whenLastOverThreshold;

	// Variables shared between tasks
	static volatile int32_t filteredReading = 0;			// latest reading of the amplifier output via the slow filter
	static volatile int32_t peakReading = 0;				// highest reading above the average since we last reported diagnostics
	static volatile bool triggered = true;					// we report triggered until the self test has passed
	static volatile SelfTestResult selfTestResult = SelfTestResult::notDone;
	static InputMonitor * volatile inputMonitor = nullptr;	// the input monitor that is using the strain gauge, or null

	static void EnterState(State newState, uint32_t now) noexcept
	{
		state = newState;
		whenStateEntered = now;
		selfTestSum = 0;
		numSelfTestReadings = 0;
	}

	// Update the LED. We leave it off for one flash time before the first flash and for an extra one after the last flash, to separate the code from other uses of the LED.
	static void UpdateLed(uint32_t now) noexcept
	{
		bool ledOn = triggered && state == State::running;	// don't light the LED if we are reporting triggered because the self test hasn't passed
		if (numFlashesWanted != 0)
		{
			const uint32_t phase = (now - whenFlashingStarted)/LedFlashMillis;
			if (phase < 2 * numFlashesWanted + 2)
			{
				ledOn = (phase & 1u) != 0 && phase < 2 * numFlashesWanted;
			}
			else
			{
				numFlashesWanted = 0;
			}
		}
		IoPort::WriteDigital(StrainLedPin, ledOn);
	}

	// Set the triggered state and pass it to the input monitor, if there is one
	static void SetTriggered(bool newState) noexcept
	{
		triggered = newState;
		InputMonitor *const monitor = inputMonitor;
		if (monitor != nullptr)
		{
			monitor->UpdateState(newState);					// this does nothing if the state hasn't changed
		}
	}

	// Check the average of the self test readings, and start reporting the result
	static void CompleteSelfTest(uint32_t now) noexcept
	{
		const int32_t bridgeReading = selfTestSum/(int32_t)SelfTestReadingsAveraged;
		const SelfTestResult result = (bridgeReading > MaxBridgeReading) ? SelfTestResult::bridgeOutputTooHigh
										: (bridgeReading < MinBridgeReading) ? SelfTestResult::bridgeOutputTooLow
											: SelfTestResult::ok;
		selfTestResult = result;
		numFlashesWanted = (uint32_t)result;
		whenFlashingStarted = now;
		EnterState((result == SelfTestResult::ok) ? State::running : State::reportingFailure, now);
		SetTriggered(result != SelfTestResult::ok);
	}

	// Process a new pair of readings when we are ready to detect contact
	static void DetectContact(int32_t difference, uint32_t now) noexcept
	{
		averageAccumulator += difference - (averageAccumulator >> AverageShift);
		const int32_t readingAboveAverage = difference - (averageAccumulator >> AverageShift);
		if (readingAboveAverage > peakReading)
		{
			peakReading = readingAboveAverage;
		}

		if (readingAboveAverage >= TriggerThreshold)
		{
			whenLastOverThreshold = now;
			SetTriggered(true);
		}
		else
		{
			SetTriggered(triggered && now - whenLastOverThreshold <= TriggerHoldMillis);
		}
	}

	// Callback for the amplifier output
	static void SignalCallback(CallbackParameter, int32_t reading) noexcept
	{
		signalReading = reading;
	}

	// Callback for the amplifier output via the slow filter. AnalogIn calls this straight after calling SignalCallback for the same set of conversions.
	// AnalogIn suspends the scheduler while it executes callbacks, so the input monitor can't be deactivated while we are using it.
	static void FilteredCallback(CallbackParameter, int32_t reading) noexcept
	{
		filteredReading = reading;
		const int32_t difference = signalReading - reading;
		const uint32_t now = millis();
		switch (state)
		{
		case State::settling:
			if (now - whenStateEntered >= StartupMillis)
			{
				EnterState(State::testing, now);
			}
			break;

		case State::testing:
			selfTestSum += signalReading;
			++numSelfTestReadings;
			if (numSelfTestReadings == SelfTestReadingsAveraged)
			{
				averageAccumulator = difference * (1 << AverageShift);		// initialise the rolling average in case the test passes
				CompleteSelfTest(now);
			}
			break;

		case State::reportingFailure:
			if (numFlashesWanted == 0)
			{
				EnterState(State::settling, now);							// as on the Smart Effector, wait and then test again
			}
			break;

		case State::running:
			DetectContact(difference, now);
			break;
		}
		UpdateLed(now);
	}
}

void StrainEffector::Init() noexcept
{
	EnterState(State::settling, millis());
	IoPort::SetPinMode(StrainLedPin, OUTPUT_LOW);
	IoPort::SetPinMode(StrainSignalPin, AIN);
	IoPort::SetPinMode(StrainFilteredPin, AIN);

	// AnalogIn converts the channels in the reverse of the order in which they were enabled but executes the callbacks in the order in which they were enabled.
	// So enable the amplifier output first, then it will be the more recent of the two readings when we calculate the difference.
	AnalogIn::EnableChannel(PinToAdcChannel(StrainSignalPin), SignalCallback, CallbackParameter(), 0);
	AnalogIn::EnableChannel(PinToAdcChannel(StrainFilteredPin), FilteredCallback, CallbackParameter(), 0);
}

bool StrainEffector::IsTriggered() noexcept
{
	return triggered;
}

bool StrainEffector::Activate(InputMonitor& monitor) noexcept
{
	inputMonitor = &monitor;
	return triggered;
}

void StrainEffector::Deactivate() noexcept
{
	inputMonitor = nullptr;
}

bool StrainEffector::SelfTestFailed(const StringRef& reply) noexcept
{
	const SelfTestResult result = selfTestResult;			// capture volatile variable
	if (result == SelfTestResult::notDone || result == SelfTestResult::ok)
	{
		return false;
	}
	reply.lcatf("Strain effector self test failed, bridge output is too %s", (result == SelfTestResult::bridgeOutputTooHigh) ? "high" : "low");
	return true;
}

// Report the bridge output, and the peak reading in Smart Effector sensitivity units. If there has been no nozzle contact then the peak reading is the noise level.
void StrainEffector::AppendDiagnostics(const StringRef& reply) noexcept
{
	if (!SelfTestFailed(reply))
	{
		reply.lcatf("Strain effector self test %s", (selfTestResult == SelfTestResult::ok) ? "passed" : "not done yet");
	}
	const float peak = (float)peakReading/CountsPerSensitivityUnit;
	peakReading = 0;
	reply.catf(", bridge output %.0fmV, peak reading %.1f, threshold %.1f, %striggered",
				(double)((float)filteredReading * MillivoltsPerCount), (double)peak, (double)DefaultSensitivity, (triggered) ? "" : "not ");
}

#endif

// End
