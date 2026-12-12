/*
 * Copyright © 2026 thisisbribery
 *
 * This file is part of The Synthstrom Audible Deluge Firmware.
 *
 * The Synthstrom Audible Deluge Firmware is free software: you can redistribute it and/or modify it under the
 * terms of the GNU General Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY;
 * without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with this program.
 * If not, see <https://www.gnu.org/licenses/>.
 */

#pragma once

#include "memory/general_memory_allocator.h"
#include <cstddef>
#include <cstdint>
#include <new>

namespace deluge::memory {

constexpr size_t kSlowBlockSpareSize = 512;
/// SlowBlock's last-resort storage, in SDRAM (general_memory_allocator.cpp)
extern uint8_t slowBlockSpare[kSlowBlockSpareSize];

/// A T owned by pointer and kept on the slow (SDRAM) heap, made along with its owner. For state that only loading,
/// saving and editing touch: keeping it out of the object keeps the owner (and its allocation size class) small in fast
/// RAM. Always valid: if SDRAM can't be had it falls back to fast RAM, and only if that fails too to a shared spare.
template <typename T>
class SlowBlock {
public:
	SlowBlock() { make(); }
	~SlowBlock() { free(); }
	SlowBlock(const SlowBlock&) = delete;
	SlowBlock& operator=(const SlowBlock&) = delete;

	[[nodiscard]] T* get() const { return block_; }
	T* operator->() const { return block_; }
	T& operator*() const { return *block_; }

private:
	[[gnu::noinline, gnu::cold]] void make() {
		void* address = GeneralMemoryAllocator::get().allocLowSpeed(sizeof(T));
		if (address == nullptr) [[unlikely]] {
			address = GeneralMemoryAllocator::get().allocMaxSpeed(sizeof(T));
		}
		block_ = (address != nullptr) ? new (address) T() : new (&spare()) T();
	}

	[[gnu::noinline, gnu::cold]] void free() {
		if (block_ != &spare()) {
			block_->~T();
			GeneralMemoryAllocator::get().dealloc(block_);
		}
		block_ = nullptr;
	}

	/// Last resort if there's no memory at all: one spare block shared by everything, so the owner still works
	static T& spare() {
		static_assert(sizeof(T) <= kSlowBlockSpareSize && alignof(T) <= 8, "SlowBlock spare too small for this type");
		return *reinterpret_cast<T*>(slowBlockSpare);
	}

	T* block_ = nullptr;
};

} // namespace deluge::memory
