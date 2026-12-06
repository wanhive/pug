/**
 * @file I2C.h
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

#ifndef WH_PHYSICAL_I2C_H_
#define WH_PHYSICAL_I2C_H_
#include <wanhive/base/unix/File.h>

/*! @namespace wanhive */
namespace wanhive {
/**
 * I2C device properties
 */
struct I2CDevice {
	/*! Slave address */
	unsigned int address;
	/*! Enable ten bit address */
	bool tenbit;
	/*! Enable packet error checking */
	bool pec;
};
/**
 * User space I2C bus driver.
 * @ref https://www.kernel.org/doc/html/latest/i2c/
 */
class I2C: protected File {
public:
	/**
	 * Constructor: creates an uninitialized instance.
	 */
	I2C() noexcept;
	/**
	 * Constructor: opens an i2c adapter (doesn't open a device).
	 * @param bus adapter's identifier
	 */
	I2C(unsigned int bus);
	/**
	 * Constructor: opens an i2c device.
	 * @param bus adapter's identifier
	 * @param address device's 7-bit address
	 */
	I2C(unsigned int bus, unsigned int address);
	/**
	 * Constructor: opens an i2c device.
	 * @param bus adapter's identifier
	 * @param device device's specification
	 */
	I2C(unsigned int bus, const I2CDevice &device);
	/**
	 * Constructor: opens an i2c adapter (doesn't open a device).
	 * @param path adapter's pathname
	 */
	I2C(const char *path);
	/**
	 * Constructor: opens an i2c device.
	 * @param path adapter's pathname
	 * @param address device's 7-bit address
	 */
	I2C(const char *path, unsigned int address);
	/**
	 * Constructor: opens an i2c device.
	 * @param path adapter's pathname
	 * @param device device's properties
	 */
	I2C(const char *path, const I2CDevice &device);
	/**
	 * Destructor
	 */
	~I2C();
	//-----------------------------------------------------------------
	/**
	 * Opens an i2c adapter (doesn't open a device).
	 * @param bus adapter's identifier
	 */
	void open(unsigned int bus);
	/**
	 * Opens an i2c device.
	 * @param bus adapter's identifier
	 * @param address device's 7-bit address
	 */
	void open(unsigned int bus, unsigned int address);
	/**
	 * Opens an i2c device.
	 * @param bus adapter's identifier
	 * @param device device's specification
	 */
	void open(unsigned int bus, const I2CDevice &device);
	/**
	 * Opens an i2c adapter (doesn't open a device).
	 * @param path adapter's pathname
	 */
	void open(const char *path);
	/**
	 * Opens an i2c device.
	 * @param path adapter's pathname
	 * @param address device's 7-bit address
	 */
	void open(const char *path, unsigned int address);
	/**
	 * Opens an i2c device.
	 * @param path adapter's pathname
	 * @param device device's properties
	 */
	void open(const char *path, const I2CDevice &device);
	/**
	 * Closes the I2C adapter.
	 * @return true on success, false on system error
	 */
	bool close() noexcept;
	//-----------------------------------------------------------------
	/**
	 * Selects a device for communication.
	 * @param address device's address
	 */
	void setAddress(unsigned int address);
	/**
	 * Returns the selected device's address.
	 * @return device's address, or invalid address if not applicable
	 */
	unsigned int getAddress() const noexcept;
	/**
	 * Enables or disables ten bit I2C address.
	 * @param enable true to enable, false to disable
	 */
	void setTenBit(bool enable);
	/**
	 * Returns the ten bit I2C address status flag.
	 * @return true if enabled, false if disabled
	 */
	bool isTenBit() const noexcept;
	/**
	 * Enables or disables SMBus packet error checking.
	 * @param enable true to enable, false to disable
	 */
	void setErrorChecking(bool enable);
	/**
	 * Returns the SMBus packet error checking status flag.
	 * @return true if enabled, false if disabled
	 */
	bool isErrorChecking() const noexcept;
	//-----------------------------------------------------------------
	/**
	 * Selects a device for communication.
	 * @param address device's address
	 */
	void select(unsigned int address);
	/**
	 * Selects a device for communication.
	 * @param device device's properties
	 */
	void select(const I2CDevice &device);
	//-----------------------------------------------------------------
	/**
	 * Returns adapter's functionality mask.
	 * @return adapter's capabilities
	 */
	unsigned long capabilities() const noexcept;
	/**
	 * Sends out the general-call reset command.
	 */
	void generalCallReset() const;
private:
	void setDevice(const I2CDevice &device);
	bool rollback(const I2CDevice &original, bool wasSelected) noexcept;
	void clear() noexcept;
	static bool validate(const I2CDevice &device) noexcept;
public:
	/*! Invalid I2C address */
	static constexpr unsigned int INVALID_ADDRESS = 0xffff;
private:
	unsigned long functions;
	I2CDevice device;
	bool selected;
};

} /* namespace wanhive */

#endif /* WH_PHYSICAL_I2C_H_ */
