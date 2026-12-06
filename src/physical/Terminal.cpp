/*
 * Terminal.cpp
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

#include "Terminal.h"
#include <wanhive/base/common/Exception.h>
#include <wanhive/base/unix/Config.h>
#include <wanhive/base/unix/SystemException.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace wanhive {

Terminal::Terminal() noexcept {

}

Terminal::Terminal(int fd) {
	open(fd);
}

Terminal::Terminal(const char *path, int flags) {
	open(path, flags);
}

Terminal::~Terminal() {
	try {
		restore();
	} catch (...) {
	}
}

void Terminal::open(int fd) {
	try {
		if (test(fd)) {
			File::set(fd);
			getAttribute(original);
		} else {
			throw Exception(EX_ARGUMENT);
		}
	} catch (const BaseException &e) {
		File::release();
		throw;
	}
}

void Terminal::open(const char *path, int flags) {
	try {
		close();
		File::open(path, flags);
		if (test(File::get())) {
			getAttribute(original);
		} else {
			throw Exception(EX_ARGUMENT);
		}
	} catch (const BaseException &e) {
		File::close();
		throw;
	}
}

int Terminal::release() noexcept {
	return File::release();
}

bool Terminal::close() noexcept {
	try {
		restore();
	} catch (...) {
	}
	return File::close();
}

void Terminal::getAttribute(TerminalConfig &tc) const {
	if (::tcgetattr(File::get(), tc.get()) == -1) {
		throw SystemException();
	}
}

void Terminal::setAttribute(const TerminalConfig &tc, int when) const {
	if (::tcsetattr(File::get(), when, tc.get()) == -1) {
		throw SystemException();
	}

	TerminalConfig current;
	getAttribute(current);
	if (!tc.equal(current)) {
		throw Exception(EX_OPERATION);
	}
}

void Terminal::restore() const {
	if (File::get() >= 0) {
		setAttribute(original, TCSAFLUSH);
	}
}

void Terminal::deviceName(char *buffer, size_t size) const {
	if (!buffer || !size) {
		throw Exception(EX_ARGUMENT);
	} else if (auto e = ::ttyname_r(File::get(), buffer, size); e != 0) {
		throw SystemException(e);
	} else {
		return;
	}
}

void Terminal::drain() const {
	if (::tcdrain(File::get()) == -1) {
		throw SystemException();
	}
}

void Terminal::flow(TerminalFlow tf) const {
	int action = -1;
	switch (tf) {
	case TerminalFlow::ENABLE_OUT:
		action = TCOON;
		break;
	case TerminalFlow::DISABLE_OUT:
		action = TCOOFF;
		break;
	case TerminalFlow::SEND_START:
		action = TCION;
		break;
	case TerminalFlow::SEND_STOP:
		action = TCIOFF;
		break;
	default:
		break;
	}

	if (::tcflow(File::get(), action) == -1) {
		throw SystemException();
	}
}

void Terminal::flush(TerminalQueue tl) const {
	auto q = (tl == TerminalQueue::INPUT) ? TCIFLUSH : TCOFLUSH;
	if (::tcflush(File::get(), q) == -1) {
		throw SystemException();
	}
}

void Terminal::flush() const {
	if (::tcflush(File::get(), TCIOFLUSH) == -1) {
		throw SystemException();
	}
}

void Terminal::sendBreak(int duration) const {
	if (::tcsendbreak(File::get(), duration) == -1) {
		throw SystemException();
	}
}

void Terminal::setBreakCondition() const {
#ifdef TIOCSBRK
	if (::ioctl(File::get(), TIOCSBRK) == -1) {
		throw SystemException();
	}
#else
	throw Exception(EX_OPERATION);
#endif
}

void Terminal::clearBreakCondition() const {
#ifdef TIOCCBRK
	if (::ioctl(File::get(), TIOCCBRK) == -1) {
		throw SystemException();
	}
#else
	throw Exception(EX_OPERATION);
#endif
}

cc_t Terminal::vdisable() const {
	auto ret = Config::path(File::get(), _PC_VDISABLE);
	if (ret == -1) {
		throw Exception(EX_ARGUMENT);
	} else {
		return ret;
	}
}

bool Terminal::test(int fd) noexcept {
	return (::isatty(fd) == 1);
}

} /* namespace wanhive */
