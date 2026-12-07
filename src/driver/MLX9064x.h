/**
 * @file MLX9064x.h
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

#ifndef WH_DRIVER_MLX9064X_H_
#define WH_DRIVER_MLX9064X_H_
#include "../physical/I2C.h"
#include <cstdint>

/*! @namespace wanhive */
namespace wanhive {
/**
 * Bare bone MLX90640/MLX90641 thermal imaging camera driver.
 * @note Provides the common I/O facilities over an I2C interface.
 * @note Responds to the I2C general-call reset command.
 */
class MLX9064x: protected I2C {
public:
	/**
	 * Constructor: creates an uninitialized instance.
	 */
	MLX9064x() noexcept;
	/**
	 * Constructor: initializes the sensor.
	 * @param bus adapter's pathname
	 * @param address device identifier
	 */
	MLX9064x(unsigned int bus, unsigned int address);
	/**
	 * Constructor: initializes the sensor.
	 * @param path adapter's pathname
	 * @param address device identifier
	 */
	MLX9064x(const char *path, unsigned int address);
	/**
	 * Destructor: closes the interface.
	 */
	~MLX9064x();
	//-----------------------------------------------------------------
	/**
	 * Initializes the sensor.
	 * @param bus adapter's identifier
	 * @param address device identifier
	 */
	void open(unsigned int bus, unsigned int address);
	/**
	 * Initializes the sensor.
	 * @param path adapter's pathname
	 * @param address device identifier
	 */
	void open(const char *path, unsigned int address);
	/**
	 * Closes the interface.
	 * @return true on success, false on system error
	 */
	bool close() noexcept;
	//-----------------------------------------------------------------
	/**
	 * Reads a word from a register.
	 * @param command register's identifier
	 * @return register's value
	 */
	uint16_t readReg(uint16_t command) const;
	/**
	 * Reads words from a register.
	 * @param command register's identifier
	 * @param count number of words to read
	 * @param data words read from the register
	 */
	void readReg(uint16_t command, uint16_t count, uint16_t *data) const;
	/**
	 * Writes a word to a register.
	 * @param command register's identifier
	 * @param data word to write
	 */
	void writeReg(uint16_t command, uint16_t data) const;
};

} /* namespace wanhive */

#endif /* WH_DRIVER_MLX9064X_H_ */
