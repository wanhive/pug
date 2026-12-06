/*
 * SPI.cpp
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

#include "SPI.h"
#include <wanhive/base/common/Exception.h>
#include <wanhive/base/unix/FStat.h>
#include <wanhive/base/unix/SystemException.h>
#include <linux/spi/spidev.h>
#include <sys/ioctl.h>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

constexpr unsigned int SPI_MAJOR = 153;

const char* pathName(unsigned bus, unsigned device, char *buffer,
		unsigned size) {
	auto ret = snprintf(buffer, size, "/dev/spidev%u.%u", bus, device);
	if (ret > 0 && ((unsigned) ret < size)) {
		return buffer;
	} else {
		throw wanhive::Exception(wanhive::EX_OVERFLOW);
	}
}

uint32_t getMode(wanhive::SPIMode mode) noexcept {
	switch (mode) {
	case wanhive::SPIMode::MODE_0:
		return SPI_MODE_0;
	case wanhive::SPIMode::MODE_1:
		return SPI_MODE_1;
	case wanhive::SPIMode::MODE_2:
		return SPI_MODE_2;
	case wanhive::SPIMode::MODE_3:
		return SPI_MODE_3;
	default:
		return SPI_MODE_0;
	}
}

wanhive::SPIMode getMode(uint32_t mode) noexcept {
	switch (mode & SPI_MODE_X_MASK) {
	case SPI_MODE_0:
		return wanhive::SPIMode::MODE_0;
	case SPI_MODE_1:
		return wanhive::SPIMode::MODE_1;
	case SPI_MODE_2:
		return wanhive::SPIMode::MODE_2;
	case SPI_MODE_3:
		return wanhive::SPIMode::MODE_3;
	default:
		return wanhive::SPIMode::MODE_0;
	}
}

}  // namespace

namespace wanhive {

SPI::SPI() noexcept {

}

SPI::SPI(unsigned int bus, unsigned int device) {
	open(bus, device);
}

SPI::SPI(unsigned int bus, unsigned int device, const SPIConfig &cfg) {
	open(bus, device, cfg);
}

SPI::SPI(const char *path) {
	open(path);
}

SPI::SPI(const char *path, const SPIConfig &cfg) {
	open(path, cfg);
}

SPI::~SPI() {

}

void SPI::open(unsigned int bus, unsigned int device) {
	char buf[64];
	open(pathName(bus, device, buf, sizeof(buf)));
}

void SPI::open(unsigned int bus, unsigned int device, const SPIConfig &cfg) {
	char buf[64];
	open(pathName(bus, device, buf, sizeof(buf)), cfg);
}

void SPI::open(const char *path) {
	try {
		File::open(path, O_RDWR);
		FStat stat(File::get());
		if (!(stat.isCharSpecialFile() && stat.majorDeviceId() == SPI_MAJOR)) {
			throw Exception(EX_OPERATION);
		}
	} catch (const BaseException &e) {
		File::close();
		throw;
	}
}

void SPI::open(const char *path, const SPIConfig &cfg) {
	try {
		open(path);
		setConfiguration(cfg);
	} catch (BaseException &e) {
		File::close();
		throw;
	}
}

bool SPI::close() noexcept {
	return File::close();
}

void SPI::getConfiguration(SPIConfig &cfg) const {
	uint32_t mode { };
	uint8_t bits { };
	uint32_t speed { };
	if (::ioctl(File::get(), SPI_IOC_RD_MODE32, &mode) == -1) {
		throw SystemException();
	} else if (ioctl(File::get(), SPI_IOC_RD_BITS_PER_WORD, &bits) == -1) {
		throw SystemException();
	} else if (ioctl(File::get(), SPI_IOC_RD_MAX_SPEED_HZ, &speed) == -1) {
		throw SystemException();
	} else {
		cfg.mode = getMode(mode);
		cfg.flags = mode & ~SPI_MODE_X_MASK;
		cfg.speed = speed;
		cfg.bits = bits;
	}
}

void SPI::setConfiguration(const SPIConfig &cfg) const {
	if (cfg.bits > 0xff || cfg.speed > 0xffffffffUL) {
		throw Exception(EX_ARGUMENT);
	}

	uint32_t speed = cfg.speed;
	uint8_t bits = cfg.bits;
	uint32_t mode = (cfg.flags & SPI_MODE_USER_MASK);
	mode &= ~SPI_MODE_X_MASK;
	mode |= getMode(cfg.mode);
	if (::ioctl(File::get(), SPI_IOC_WR_MODE32, &mode) == -1) {
		throw SystemException();
	} else if (::ioctl(File::get(), SPI_IOC_WR_BITS_PER_WORD, &bits) == -1) {
		throw SystemException();
	} else if (::ioctl(File::get(), SPI_IOC_WR_MAX_SPEED_HZ, &speed) == -1) {
		throw SystemException();
	} else {
		//success
	}
}

void SPI::transfer(const void *tx, unsigned int txBytes, void *rx,
		unsigned int rxBytes) const {
	if ((!tx && txBytes) || (!rx && rxBytes)) {
		throw Exception(EX_ARGUMENT);
	}

	struct spi_ioc_transfer sit[2] { };
	struct spi_ioc_transfer *sv { };
	unsigned int n { };

	if (tx && txBytes) {
		sv = &sit[0];
		n += 1;
		sit[0].tx_buf = reinterpret_cast<uintptr_t>(tx);
		sit[0].len = txBytes;
	}

	if (rx && rxBytes) {
		if (!sv) {
			sv = &sit[1];
		}
		n += 1;
		sit[1].rx_buf = reinterpret_cast<uintptr_t>(rx);
		sit[1].len = rxBytes;
	}

	if (n && (::ioctl(File::get(), SPI_IOC_MESSAGE(n), sv) == -1)) {
		throw SystemException();
	} else {
		return;
	}
}

void SPI::transfer(const void *tx, void *rx, unsigned int bytes) const {
	if (!tx && !rx && bytes) {
		throw Exception(EX_ARGUMENT);
	}

	if (!bytes) {
		return;
	}

	struct spi_ioc_transfer sit { };

	sit.tx_buf = reinterpret_cast<uintptr_t>(tx);
	sit.rx_buf = reinterpret_cast<uintptr_t>(rx);
	sit.len = bytes;

	if (::ioctl(File::get(), SPI_IOC_MESSAGE(1), &sit) == -1) {
		throw SystemException();
	} else {
		return;
	}
}

} /* namespace wanhive */
