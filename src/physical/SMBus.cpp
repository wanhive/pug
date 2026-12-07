/*
 * SMBus.cpp
 *
 * Copyright (C) 2023 Amit Kumar (amitkriit@gmail.com)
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

#include "SMBus.h"
#include <wanhive/base/common/Exception.h>
#include <wanhive/base/unix/SystemException.h>
extern "C" {
#include <linux/i2c-dev.h>
#include <i2c/smbus.h>
}

namespace wanhive {

static_assert(SMBus::MAX_BLOCK_SIZE == I2C_SMBUS_BLOCK_MAX,
		"SMBus::MAX_BLOCK_SIZE mismatch with I2C_SMBUS_BLOCK_MAX");

SMBus::SMBus() noexcept {

}

SMBus::SMBus(unsigned int bus) :
		I2C { bus } {

}

SMBus::SMBus(unsigned int bus, unsigned int address) :
		I2C { bus, address } {

}

SMBus::SMBus(unsigned int bus, const SMBusDevice &device) :
		I2C { bus, { device.address, false, device.pec } } {

}

SMBus::SMBus(const char *path) :
		I2C { path } {

}

SMBus::SMBus(const char *path, unsigned int address) :
		I2C { path, address } {

}

SMBus::SMBus(const char *path, const SMBusDevice &device) :
		I2C { path, { device.address, false, device.pec } } {

}

SMBus::~SMBus() {

}

void SMBus::open(unsigned int bus) {
	I2C::open(bus);
}

void SMBus::open(unsigned int bus, unsigned int address) {
	I2C::open(bus, address);
}

void SMBus::open(unsigned int bus, const SMBusDevice &device) {
	I2C::open(bus, { device.address, false, device.pec });
}

void SMBus::open(const char *path) {
	I2C::open(path);
}

void SMBus::open(const char *path, unsigned int address) {
	I2C::open(path, address);
}

void SMBus::open(const char *path, const SMBusDevice &device) {
	I2C::open(path, { device.address, false, device.pec });
}

bool SMBus::close() noexcept {
	return I2C::close();
}

void SMBus::setAddress(unsigned int address) {
	I2C::setAddress(address);
}

unsigned int SMBus::getAddress() const noexcept {
	return I2C::getAddress();
}

void SMBus::setErrorChecking(bool enable) {
	I2C::setErrorChecking(enable);
}

bool SMBus::isErrorChecking() const noexcept {
	return I2C::isErrorChecking();
}

void SMBus::select(unsigned int address) {
	I2C::select(address);
}

void SMBus::select(const SMBusDevice &device) {
	I2C::select( { device.address, false, device.pec });
}

unsigned long SMBus::capabilities() const noexcept {
	return I2C::capabilities();
}

unsigned int SMBus::read(unsigned char command, unsigned int count,
		void *buffer) const {
	if (count == 0) {
		return 0;
	} else if (count > MAX_BLOCK_SIZE) {
		throw Exception(EX_OVERFLOW);
	}

	auto rv = i2c_smbus_read_i2c_block_data(File::get(), command, count,
			static_cast<unsigned char*>(buffer));
	if (rv < 0) {
		throw SystemException();
	} else {
		return rv;
	}
}

void SMBus::write(unsigned char command, unsigned int count,
		const void *buffer) const {
	if (count == 0) {
		return;
	} else if (count > MAX_BLOCK_SIZE) {
		throw Exception(EX_OVERFLOW);
	}

	auto rv = i2c_smbus_write_i2c_block_data(File::get(), command, count,
			static_cast<const unsigned char*>(buffer));
	if (rv < 0) {
		throw SystemException();
	}
}

unsigned int SMBus::readBlock(unsigned char command, void *buffer) const {
	auto rv = i2c_smbus_read_block_data(File::get(), command,
			static_cast<unsigned char*>(buffer));
	if (rv < 0) {
		throw SystemException();
	} else {
		return rv;
	}
}

void SMBus::writeBlock(unsigned char command, unsigned int count,
		const void *buffer) const {
	if (count == 0) {
		return;
	} else if (count > MAX_BLOCK_SIZE) {
		throw Exception(EX_OVERFLOW);
	}

	auto rv = i2c_smbus_write_block_data(File::get(), command, count,
			static_cast<const unsigned char*>(buffer));
	if (rv < 0) {
		throw SystemException();
	}
}

void SMBus::read(unsigned char command, unsigned char &value) const {
	auto rv = i2c_smbus_read_byte_data(File::get(), command);
	if (rv < 0) {
		throw SystemException();
	} else {
		value = rv & 0xFF;
	}
}

unsigned char SMBus::readByte(unsigned char command) const {
	auto rv = i2c_smbus_read_byte_data(File::get(), command);
	if (rv < 0) {
		throw SystemException();
	} else {
		return (rv & 0xFF);
	}
}

void SMBus::write(unsigned char command, unsigned char value) const {
	if (i2c_smbus_write_byte_data(File::get(), command, value) < 0) {
		throw SystemException();
	}
}

void SMBus::read(unsigned char command, unsigned short &value) const {
	auto rv = i2c_smbus_read_word_data(File::get(), command);
	if (rv < 0) {
		throw SystemException();
	} else {
		value = rv & 0xFFFF;
	}
}

unsigned short SMBus::readWord(unsigned char command) const {
	auto rv = i2c_smbus_read_word_data(File::get(), command);
	if (rv < 0) {
		throw SystemException();
	} else {
		return (rv & 0xFFFF);
	}
}

void SMBus::write(unsigned char command, unsigned short value) const {
	if (i2c_smbus_write_word_data(File::get(), command, value) < 0) {
		throw SystemException();
	}
}

void SMBus::read(unsigned char &value) const {
	auto rv = i2c_smbus_read_byte(File::get());
	if (rv < 0) {
		throw SystemException();
	} else {
		value = rv & 0xFF;
	}
}

unsigned char SMBus::read() const {
	auto rv = i2c_smbus_read_byte(File::get());
	if (rv < 0) {
		throw SystemException();
	} else {
		return (rv & 0xFF);
	}
}

void SMBus::write(unsigned char value) const {
	if (i2c_smbus_write_byte(File::get(), value) < 0) {
		throw SystemException();
	}
}

void SMBus::quickWrite(unsigned char value) const {
	if (i2c_smbus_write_quick(File::get(), value ? 1 : 0) < 0) {
		throw SystemException();
	}
}

unsigned int SMBus::process(unsigned char command, unsigned int count,
		void *buffer) const {
	if ((count == 0) || (count > (MAX_BLOCK_SIZE - 1))) {
		throw Exception(EX_ARGUMENT);
	}

	auto rv = i2c_smbus_block_process_call(File::get(), command, count,
			static_cast<unsigned char*>(buffer));
	if (rv < 0) {
		throw SystemException();
	} else {
		return rv;
	}
}

unsigned short SMBus::process(unsigned char command,
		unsigned short value) const {
	auto rv = i2c_smbus_process_call(File::get(), command, value);
	if (rv < 0) {
		throw SystemException();
	} else {
		return (rv & 0xFFFF);
	}
}

} /* namespace wanhive */
