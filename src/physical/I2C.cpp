/*
 * I2C.cpp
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

#include "I2C.h"
#include <wanhive/base/common/Exception.h>
#include <wanhive/base/unix/FStat.h>
#include <wanhive/base/unix/SystemException.h>
#include <sys/ioctl.h>
extern "C" {
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
}
#include<cstdio>

namespace {

constexpr unsigned int I2C_MAJOR = 89;
constexpr unsigned int MAX_7BIT = 0x7f;
constexpr unsigned int MAX_10BIT = 0x3ff;

const char* pathName(unsigned id, char *buffer, unsigned size) {
	auto ret = snprintf(buffer, size, "/dev/i2c-%u", id);
	if (ret > 0 && ((unsigned) ret < size)) {
		return buffer;
	} else {
		throw wanhive::Exception(wanhive::EX_OVERFLOW);
	}
}

}  // namespace

namespace wanhive {

I2C::I2C() noexcept {
	clear();
}

I2C::I2C(unsigned int bus) {
	open(bus);
}

I2C::I2C(unsigned int bus, unsigned int address) {
	open(bus, address);
}

I2C::I2C(unsigned int bus, const I2CDevice &device) {
	open(bus, device);
}

I2C::I2C(const char *path) {
	open(path);
}

I2C::I2C(const char *path, unsigned int address) {
	open(path, address);
}

I2C::I2C(const char *path, const I2CDevice &device) {
	open(path, device);
}

I2C::~I2C() {

}

void I2C::open(unsigned int bus) {
	char path[64];
	open(pathName(bus, path, sizeof(path)));
}

void I2C::open(unsigned int bus, unsigned int address) {
	char buf[64];
	open(pathName(bus, buf, sizeof(buf)), address);
}

void I2C::open(unsigned int bus, const I2CDevice &device) {
	char buf[64];
	open(pathName(bus, buf, sizeof(buf)), device);
}

void I2C::open(const char *path) {
	try {
		clear();
		File::open(path, O_RDWR);

		FStat stat(File::get());
		if (!(stat.isCharSpecialFile() && stat.majorDeviceId() == I2C_MAJOR)) {
			throw Exception(EX_OPERATION);
		}

		if (::ioctl(File::get(), I2C_FUNCS, &functions) == -1) {
			throw SystemException();
		}
	} catch (const BaseException &e) {
		close();
		throw;
	}
}

void I2C::open(const char *path, unsigned int address) {
	try {
		open(path);
		select(address);
	} catch (const BaseException &e) {
		close();
		throw;
	}
}

void I2C::open(const char *path, const I2CDevice &device) {
	try {
		open(path);
		select(device);
	} catch (const BaseException &e) {
		close();
		throw;
	}
}

bool I2C::close() noexcept {
	clear();
	return File::close();
}

void I2C::setAddress(unsigned int address) {
	if (!validate( { address, device.tenbit, device.pec })) {
		throw Exception(EX_ARGUMENT);
	} else if (selected() && (address == device.address)) {
		return;
	} else if (::ioctl(File::get(), I2C_SLAVE,
			static_cast<unsigned long>(address)) == -1) {
		throw SystemException();
	} else {
		device.address = address;
	}
}

unsigned int I2C::getAddress() const noexcept {
	return device.address;
}

void I2C::setTenBit(bool enable) {
	if (enable == device.tenbit) {
		return;
	} else if (enable && !(functions & I2C_FUNC_10BIT_ADDR)) {
		throw Exception(EX_OPERATION);
	} else if (!enable && selected() && !validate( { device.address, false,
			device.pec })) {
		throw Exception(EX_ARGUMENT);
	} else if (::ioctl(File::get(), I2C_TENBIT, (enable ? 1UL : 0UL)) == -1) {
		throw SystemException();
	} else {
		device.tenbit = enable;
	}
}

bool I2C::isTenBit() const noexcept {
	return device.tenbit;
}

void I2C::setErrorChecking(bool enable) {
	if (enable == device.pec) {
		return;
	} else if (enable && !(functions & (I2C_FUNC_SMBUS_PEC | I2C_FUNC_I2C))) {
		throw Exception(EX_OPERATION);
	} else if (::ioctl(File::get(), I2C_PEC, (enable ? 1UL : 0UL)) == -1) {
		throw SystemException();
	} else {
		device.pec = enable;
	}
}

bool I2C::isErrorChecking() const noexcept {
	return device.pec;
}

void I2C::select(unsigned int address) {
	select( { address, device.tenbit, device.pec });
}

void I2C::select(const I2CDevice &device) {
	if (!validate(device)) {
		throw Exception(EX_ARGUMENT);
	}

	auto original = this->device;
	try {
		setDevice(device);
	} catch (const BaseException &e) {
		rollback(original);
		throw;
	}
}

unsigned long I2C::capabilities() const noexcept {
	return functions;
}

void I2C::generalCallReset() const {
	if (!(functions & I2C_FUNC_I2C)) {
		throw Exception(EX_OPERATION);
	}

	unsigned char command = 0x06;
	i2c_msg msg { };
	msg.addr = 0x00;
	msg.flags = 0;
	msg.len = 1;
	msg.buf = &command;

	i2c_rdwr_ioctl_data data { };
	data.msgs = &msg;
	data.nmsgs = 1;

	if (::ioctl(File::get(), I2C_RDWR, &data) == -1) {
		throw SystemException();
	}
}

bool I2C::selected() const noexcept {
	return device.address != INVALID_ADDRESS;
}

void I2C::setDevice(const I2CDevice &device) {
	if (device.tenbit) {
		setTenBit(true);
		setAddress(device.address);
	} else {
		setAddress(device.address);
		setTenBit(false);
	}
	setErrorChecking(device.pec);
}

bool I2C::rollback(const I2CDevice &original) noexcept {
	try {
		if (original.address != INVALID_ADDRESS) {
			setDevice(original);
			return true;
		} else if (!selected()) {
			setTenBit(original.tenbit);
			setErrorChecking(original.pec);
			return true;
		} else {
			close();
			return false;
		}
	} catch (...) {
		close();
		return false;
	}
}

void I2C::clear() noexcept {
	functions = { };
	device = { INVALID_ADDRESS, false, false };
}

bool I2C::validate(const I2CDevice &device) noexcept {
	if (!device.tenbit) {
		return ((device.address > 0) && (device.address <= MAX_7BIT));
	} else {
		return (device.address <= MAX_10BIT);
	}
}

} /* namespace wanhive */
