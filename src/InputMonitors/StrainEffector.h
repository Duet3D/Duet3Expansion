/*
 * StrainEffector.h
 *
 *  Created on: 31 Dec 2026
 *      Author: David
 *
 *  Nozzle contact detection using a Smart Effector strain gauge and amplifier connected to two ADC inputs of the MCU
 */

#ifndef SRC_INPUTMONITORS_STRAINEFFECTOR_H_
#define SRC_INPUTMONITORS_STRAINEFFECTOR_H_

#include <RepRapFirmware.h>

#if SUPPORT_STRAIN_EFFECTOR

class InputMonitor;

namespace StrainEffector
{
	void Init() noexcept;									// start taking readings, call this after initialising the analog input subsystem
	bool IsTriggered() noexcept;							// return true if we have detected nozzle contact
	bool Activate(InputMonitor& monitor) noexcept;			// start reporting state changes to an input monitor, returning the current state
	void Deactivate() noexcept;								// stop reporting state changes
	bool SelfTestFailed(const StringRef& reply) noexcept;	// if the last self test failed, append the reason to the reply and return true
	void AppendDiagnostics(const StringRef& reply) noexcept;
}

#endif

#endif /* SRC_INPUTMONITORS_STRAINEFFECTOR_H_ */
