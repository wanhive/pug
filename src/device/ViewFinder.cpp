/*
 * ViewFinder.cpp
 *
 * Copyright (C) 2025 Wanhive Systems Private Limited (info@wanhive.com)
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

#include "ViewFinder.h"
#include <wanhive/base/common/Exception.h>
#include <wanhive/base/common/Memory.h>
#include <wanhive/base/unix/SystemException.h>
#include <sys/mman.h>
#include <cstring>

namespace wanhive {

ViewFinder::ViewFinder() {
	setup(0, 0);
}

ViewFinder::ViewFinder(unsigned int height, unsigned int width) {
	setup(height, width);
}

ViewFinder::~ViewFinder() {
	clear();
}

bool ViewFinder::capture(RawImage &image) {
	try {
		libcamera::Request *request { };
		if (queue.get(request)) {
			auto status = capture(request, image);
			reuse(request);
			return status;
		} else {
			return false;
		}
	} catch (...) {
		throw Exception(EX_OPERATION);
	}
}

bool ViewFinder::capture(Image &image) {
	try {
		libcamera::Request *request { };
		if (queue.get(request)) {
			auto status = capture(request, image);
			reuse(request);
			return status;
		} else {
			return false;
		}
	} catch (...) {
		throw Exception(EX_OPERATION);
	}
}

bool ViewFinder::capture(Image &image, unsigned int quality) {
	try {
		libcamera::Request *request { };
		if (queue.get(request)) {
			auto status = capture(request, image, quality);
			reuse(request);
			return status;
		} else {
			return false;
		}
	} catch (...) {
		throw Exception(EX_OPERATION);
	}
}

bool ViewFinder::capture(libcamera::Request *request, RawImage &image) noexcept {
	try {
		const auto &data = mapped.at(request);
		captured.raw.size = 0;
		//-----------------------------------------------------------------
		/* Configure metadata first to determine actual payload bytesused */
		auto &buffers = request->buffers();
		for (auto &buffer : buffers) {
			auto &cfg = buffer.first->configuration();
			auto &metadata = buffer.second->metadata();
			captured.raw.height = cfg.size.height;
			captured.raw.width = cfg.size.width;
			captured.meta.fourcc = cfg.pixelFormat.fourcc();
			captured.meta.stride = cfg.stride;
			for (auto &plane : metadata.planes()) {
				captured.raw.size += plane.bytesused;
			}
		}

		if (captured.raw.size == 0 || captured.raw.size > data.second) {
			captured.raw.size = data.second;
		}
		//-----------------------------------------------------------------
		/* Copy the mapped data */
		provision(captured.raw.size);
		::memcpy(captured.raw.data, data.first, captured.raw.size);

		image = captured;
		return true;
	} catch (...) {
		return false;
	}
}

bool ViewFinder::capture(libcamera::Request *request, Image &image) noexcept {
	try {
		RawImage cap { };
		const auto &raw = mapped.at(request);
		cap.raw.data = static_cast<unsigned char*>(raw.first);
		cap.meta.bytes = raw.second;
		cap.raw.size = 0;
		//-----------------------------------------------------------------
		auto &buffers = request->buffers();
		for (auto &buffer : buffers) {
			auto &cfg = buffer.first->configuration();
			auto &metadata = buffer.second->metadata();
			cap.meta.stride = cfg.stride;
			cap.meta.fourcc = cfg.pixelFormat.fourcc();
			cap.raw.width = cfg.size.width;
			cap.raw.height = cfg.size.height;
			for (auto &plane : metadata.planes()) {
				cap.raw.size += plane.bytesused;
			}
		}
		//-----------------------------------------------------------------
		jpeg.convert(cap, image);
		return true;
	} catch (...) {
		return false;
	}
}

bool ViewFinder::capture(libcamera::Request *request, Image &image,
		unsigned int quality) noexcept {
	jpeg.setQuality(quality);
	return capture(request, image);
}

void ViewFinder::setup(unsigned int height, unsigned int width) {
	try {
		captured = { };
		acquire();
		configure(height, width);
		allocate();
	} catch (const BaseException &e) {
		clear();
		throw;
	} catch (...) {
		clear();
		throw Exception(EX_RESOURCE);
	}
}

void ViewFinder::acquire() {
	cm = std::make_unique<libcamera::CameraManager>();
	if (cm->start() < 0) {
		throw Exception(EX_OPERATION);
	}

	auto cameras = cm->cameras();
	if (cameras.empty()) {
		throw Exception(EX_RESOURCE);
	}

	camera = cm->get(cameras[0]->id());
	if (!camera || camera->acquire() < 0) {
		throw Exception(EX_RESOURCE);
	}
	acquired = true;
}

void ViewFinder::configure(unsigned int height, unsigned int width) {
	constexpr libcamera::PixelFormat preferred[] = { libcamera::formats::YUV420,
			libcamera::formats::MJPEG, libcamera::formats::YUYV };

	auto configured { false };
	for (const auto &fmt : preferred) {
		config = camera->generateConfiguration( {
				libcamera::StreamRole::Viewfinder });
		if (!config || config->empty()) {
			throw Exception(EX_RESOURCE);
		}

		auto &scfg = config->at(0);
		if (height && width) {
			scfg.size.height = height;
			scfg.size.width = width;
		}
		scfg.pixelFormat = fmt;
		scfg.bufferCount = 2;
		scfg.stride = 0;

		if (config->validate() != libcamera::CameraConfiguration::Invalid
				&& scfg.pixelFormat == fmt) {
			configured = true;
			break;
		}
	}

	if (!configured) {
		throw Exception(EX_OPERATION);
	}

	if (camera->configure(config.get()) < 0) {
		throw Exception(EX_OPERATION);
	}
}

void ViewFinder::allocate() {
	allocator = std::make_unique<libcamera::FrameBufferAllocator>(camera);
	for (auto &scfg : *config) {
		if (allocator->allocate(scfg.stream()) < 0) {
			throw Exception(EX_MEMORY);
		}

		auto stream = scfg.stream();
		auto &buffers = allocator->buffers(stream);
		//-----------------------------------------------------------------
		/* Queue up the requests */
		for (auto &buffer : buffers) {
			if (buffer->planes().empty()) {
				throw Exception(EX_OPERATION);
			}

			auto request = camera->createRequest();
			if (!request) {
				throw Exception(EX_MEMORY);
			}

			if (request->addBuffer(stream, buffer.get()) < 0) {
				throw Exception(EX_OPERATION);
			}
			//-----------------------------------------------------------------
			/* Verify contiguous single-fd layout and memory map */
			const auto &firstPlane = buffer->planes()[0];
			const auto fd = firstPlane.fd.get();
			unsigned long bytes { };

			for (const auto &plane : buffer->planes()) {
				if (plane.fd.get() != fd
						|| plane.offset != (firstPlane.offset + bytes)) {
					throw Exception(EX_OPERATION);
				}
				bytes += plane.length;
			}

			requests.push_back(std::move(request));
			allocate(request.get(), fd, firstPlane.offset, bytes);
		}
	}
	//-----------------------------------------------------------------
	queue.initialize(requests.size() + 1);
	camera->requestCompleted.connect(this, &ViewFinder::process);
	if (camera->start() < 0) {
		camera->requestCompleted.disconnect(this, &ViewFinder::process);
		throw Exception(EX_OPERATION);
	}
	started = true;

	for (auto &request : requests) {
		if (camera->queueRequest(request.get()) < 0) {
			throw Exception(EX_OPERATION);
		}
	}
}

void ViewFinder::process(libcamera::Request *request) {
	if (request->status() == libcamera::Request::RequestCancelled) {
		return;
	}

	queue.put(request);
}

void ViewFinder::reuse(libcamera::Request *request) {
	request->reuse(libcamera::Request::ReuseBuffers);
	if (camera->queueRequest(request) < 0) {
		throw Exception(EX_OPERATION);
	}
}

void ViewFinder::clear() noexcept {
	if (camera) {
		if (started) {
			camera->stop();
			camera->requestCompleted.disconnect(this, &ViewFinder::process);
			started = false;
		}
		queue.clear();
		for (auto &itr : mapped) {
			::munmap(itr.second.first, itr.second.second);
		}

		mapped.clear();
		requests.clear();
		if (allocator && config) {
			for (auto &scfg : *config) {
				allocator->free(scfg.stream());
			}
		}

		allocator.reset();
		config.reset();
		if (acquired) {
			camera->release();
			acquired = false;
		}
		camera.reset();
	}

	if (cm) {
		cm->stop();
		cm.reset();
	}

	Memory<unsigned char>::free(captured.raw.data);
	captured = { };
}

void ViewFinder::allocate(libcamera::Request *request, int fd, off_t offset,
		unsigned long bytes) {
	void *buf = ::mmap(nullptr, bytes, PROT_READ, MAP_SHARED, fd, offset);
	if (buf == MAP_FAILED) {
		throw SystemException();
	}

	try {
		mapped[request] = { buf, bytes };
	} catch (...) {
		::munmap(buf, bytes);
		throw;
	}
}

void ViewFinder::provision(unsigned long capacity) {
	if (capacity && (captured.meta.bytes < capacity)) {
		Memory<unsigned char, false>::resize(captured.raw.data, capacity);
		captured.meta.bytes = capacity;
	}
}

} /* namespace wanhive */
