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
#include <new>

namespace deluge::memory {

/// A T owned by pointer, made on the fast heap the first time something needs it. For state only some sounds use:
/// keeping it out of the object keeps Sound (and so every kit row) inside its allocation size class.
template <typename T>
class LazyBlock {
public:
	LazyBlock() = default;
	~LazyBlock() { reset(); }
	LazyBlock(const LazyBlock&) = delete;
	LazyBlock& operator=(const LazyBlock&) = delete;

	/// The block, or nullptr if nothing has needed it yet
	[[nodiscard]] T* get() const { return block_; }

	/// The block, made now if needed. nullptr only if there's no memory left for it
	[[nodiscard]] T* getOrMake() {
		if (block_ == nullptr) [[unlikely]] {
			make();
		}
		return block_;
	}

	void reset() {
		if (block_ != nullptr) {
			free();
		}
	}

private:
	/// Out of line: the allocator call would otherwise be inlined at every getOrMake(), and this code runs from on-chip
	/// RAM too
	[[gnu::noinline, gnu::cold]] void make() {
		void* address = GeneralMemoryAllocator::get().allocMaxSpeed(sizeof(T));
		if (address != nullptr) {
			block_ = new (address) T();
		}
	}

	[[gnu::noinline, gnu::cold]] void free() {
		block_->~T();
		GeneralMemoryAllocator::get().dealloc(block_);
		block_ = nullptr;
	}

	T* block_ = nullptr;
};

} // namespace deluge::memory
