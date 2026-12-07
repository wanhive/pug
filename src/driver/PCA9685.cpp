/*
 * PCA9685.cpp
 *
 * Copyright (C) 2024 Wanhive Systems Private Limited (info@wanhive.com)
 *
 * SPDX License Identifier: GPL-3.0-or-later
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.

 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 */

#include "PCA9685.h"
#include <wanhive/base/common/Exception.h>
#include <wanhive/base/ds/Twiddler.h>
#include <wanhive/base/Timer.h>

namespace {

constexpr unsigned char MODE1_REG = 0x00;
constexpr unsigned char MODE2_REG = 0x01;
constexpr unsigned char PRESCALE_REG = 0xFE;

constexpr unsigned char RESTART_MASK = 0x80;
constexpr unsigned char SLEEP_MASK = 0x10;
constexpr unsigned char AI_MASK = 0x20;
constexpr unsigned char FULL_MASK = 0x10;
constexpr unsigned char INVRT_MASK = 0x10;
constexpr unsigned char TOTEMPOLE_MASK = 0x04;

/*
 * Locates the correct LEDX_ON_L register for the pin number starting at 0.
 */
unsigned char baseRegister(unsigned int pin) noexcept {
	constexpr unsigned char LED0_ON_L = 0x06; //First LED
	constexpr unsigned char ALL_LED_ON_L = 0xFA; //All LED
	if (pin < wanhive::PCA9685::ALL_PIN) {
		return static_cast<unsigned char>(LED0_ON_L + (pin * 4));
	} else {
		return ALL_LED_ON_L;
	}
}

/*
 * Calculates achieved frequency
 */
unsigned int calculateFrequency(unsigned char prescale) noexcept {
	return static_cast<unsigned int>((static_cast<double>(wanhive::PCA9685::OSC_CLOCK)
			/ (wanhive::PCA9685::PWM_MAX * (prescale + 1))) + 0.5);
}

}  // namespace

namespace wanhive {

PCA9685::PCA9685() noexcept {

}

PCA9685::PCA9685(unsigned int bus, unsigned int address) :
		SMBus { bus, address } {
	setup();
}

PCA9685::PCA9685(const char *path, unsigned int address) :
		SMBus { path, address } {
	setup();
}

PCA9685::~PCA9685() noexcept {

}

void PCA9685::open(unsigned int bus, unsigned int address) {
	try {
		SMBus::open(bus, address);
		setup();
	} catch (...) {
		close();
		throw;
	}
}

void PCA9685::open(const char *path, unsigned int address) {
	try {
		SMBus::open(path, address);
		setup();
	} catch (...) {
		close();
		throw;
	}
}

bool PCA9685::close() noexcept {
	return SMBus::close();
}

void PCA9685::restart() const {
	auto state = SMBus::readByte(MODE1_REG);
	state &= ~(SLEEP_MASK | RESTART_MASK);
	SMBus::write(MODE1_REG, state);
	Timer::sleep(1);
	state |= RESTART_MASK;
	SMBus::write(MODE1_REG, state);
}

void PCA9685::sleep() const {
	auto state = SMBus::readByte(MODE1_REG);
	state |= SLEEP_MASK;
	state &= ~RESTART_MASK;
	SMBus::write(MODE1_REG, state);
}

void PCA9685::wakeUp() const {
	auto state = SMBus::readByte(MODE1_REG);
	state &= ~(SLEEP_MASK | RESTART_MASK);
	SMBus::write(MODE1_REG, state);
	Timer::sleep(1);
}

void PCA9685::getOutputMode(bool &invert, bool &openDrain) const {
	auto state = SMBus::readByte(MODE2_REG);
	invert = (state & INVRT_MASK);
	openDrain = !(state & TOTEMPOLE_MASK);
}

void PCA9685::setOutputMode(bool invert, bool openDrain) const {
	auto state = SMBus::readByte(MODE2_REG);

	if (invert) {
		state |= INVRT_MASK;
	} else {
		state &= ~INVRT_MASK;
	}

	if (openDrain) {
		state &= ~TOTEMPOLE_MASK;
	} else {
		state |= TOTEMPOLE_MASK;
	}

	SMBus::write(MODE2_REG, state);
}

unsigned int PCA9685::getFrequency() const {
	return calculateFrequency(SMBus::readByte(PRESCALE_REG));
}

unsigned int PCA9685::setFrequency(unsigned int frequency) const {
	/*
	 * Using the internal oscillator
	 * Limit the frequency to the range [MIN_FREQUENCY, MAX_FREQUENCY]
	 * The data sheet says 24Hz to 1526Hz
	 */
	constexpr unsigned char PRESCALE_MIN = 0x03;

	if (frequency < MIN_FREQUENCY) {
		frequency = MIN_FREQUENCY;
	} else if (frequency > MAX_FREQUENCY) {
		frequency = MAX_FREQUENCY;
	} else {
		//OK
	}

	auto prescale = static_cast<unsigned char>(((static_cast<double>(OSC_CLOCK)
			/ (frequency * PWM_MAX)) + 0.5) - 1);

	if (prescale < PRESCALE_MIN) { //Just in case
		prescale = PRESCALE_MIN;
	}

	auto state = SMBus::readByte(MODE1_REG);
	//Clear the restart bit
	state &= ~RESTART_MASK;
	//Go to sleep (set the sleep bit)
	state |= SLEEP_MASK;
	SMBus::write(MODE1_REG, state);
	//Set prescale
	SMBus::write(PRESCALE_REG, prescale);
	//Wake up (clear the sleep bit)
	state &= ~SLEEP_MASK;
	SMBus::write(MODE1_REG, state);
	//Allow the oscillator to stabilize
	Timer::sleep(1);
	//Restart PWM and ensure Auto-Increment stays enabled
	state |= (RESTART_MASK | AI_MASK);
	SMBus::write(MODE1_REG, state);

	return calculateFrequency(prescale);
}

void PCA9685::pwmWrite(unsigned int pin, unsigned int value) const {
	if (value >= PWM_MAX) {
		fullOn(pin, true);
	} else if (value > 0) {
		write(pin, 0, value);
	} else {
		fullOff(pin, true);
	}
}

void PCA9685::digitalWrite(unsigned int pin, bool value) const {
	if (value) {
		fullOn(pin, true);
	} else {
		fullOff(pin, true);
	}
}

void PCA9685::write(unsigned int pin, unsigned short on,
		unsigned short off) const {
	//Use only the lowest 12 bits, clear the full-on and full-off bits
	on &= 0x0FFF;
	off &= 0x0FFF;

	//Atomically write LEDX_ON_L, LEDX_ON_H, LEDX_OFF_L, LEDX_OFF_H
	const unsigned char data[4] = { static_cast<unsigned char>(on & 0xFF),
			static_cast<unsigned char>((on >> 8) & 0xFF),
			static_cast<unsigned char>(off & 0xFF),
			static_cast<unsigned char>((off >> 8) & 0xFF) };
	SMBus::write(baseRegister(pin), sizeof(data), data);
}

void PCA9685::read(unsigned int pin, unsigned short &on,
		unsigned short &off) const {
	//Reading ALL_LED registers always returns 0x00
	unsigned char data[4] { };
	SMBus::read(baseRegister(pin), sizeof(data), data);
	on = static_cast<unsigned short>(data[0] | (data[1] << 8));
	off = static_cast<unsigned short>(data[2] | (data[3] << 8));
}

void PCA9685::fullOn(unsigned int pin, bool flag) const {
	auto reg = static_cast<unsigned char>(baseRegister(pin) + 1); //LEDX_ON_H
	auto state = SMBus::readByte(reg);
	state = Twiddler::mask(state, FULL_MASK, flag);
	SMBus::write(reg, state);

	//Because full-off takes precedence
	if (flag) {
		fullOff(pin, false);
	}
}

void PCA9685::fullOff(unsigned int pin, bool flag) const {
	auto reg = static_cast<unsigned char>(baseRegister(pin) + 3); //LEDX_OFF_H
	auto state = SMBus::readByte(reg);
	state = Twiddler::mask(state, FULL_MASK, flag);
	SMBus::write(reg, state);
}

void PCA9685::pulse(unsigned int pin, unsigned int delay,
		unsigned int duty) const {
	if (duty == 0) {
		fullOff(pin, true);
		return;
	} else if (duty >= 100) {
		fullOn(pin, true);
		return;
	}

	if (delay > 100) {
		delay = 100;
	}

	unsigned short on = ((PWM_MAX * (delay / 100.0f)) + 0.5f);
	unsigned short high = ((PWM_MAX * (duty / 100.0f)) + 0.5f);
	unsigned short total = (on + high);
	unsigned short off = (total <= PWM_MAX) ? total : (total - PWM_MAX);

	on = (on > 0) ? (on - 1) : on;
	off = (off > 0) ? (off - 1) : off;
	write(pin, on, off);
}

void PCA9685::setup() const {
	auto state = SMBus::readByte(MODE1_REG);
	//Enable register auto-increment
	state = (state & ~RESTART_MASK) | AI_MASK;
	SMBus::write(MODE1_REG, state);
}

} /* namespace wanhive */
